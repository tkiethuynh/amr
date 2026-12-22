#include <NvInfer.h>
#include <cuda_runtime_api.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace {

constexpr int kInputW = 320;
constexpr int kInputH = 320;
constexpr int kNumClasses = 80;
constexpr int kNumAnchors = 2100;

const char* kCocoNames[kNumClasses] = {
    "person",        "bicycle",      "car",           "motorcycle",    "airplane",     "bus",
    "train",         "truck",        "boat",          "traffic light", "fire hydrant", "stop sign",
    "parking meter", "bench",        "bird",          "cat",           "dog",          "horse",
    "sheep",         "cow",          "elephant",      "bear",          "zebra",        "giraffe",
    "backpack",      "umbrella",     "handbag",       "tie",           "suitcase",     "frisbee",
    "skis",          "snowboard",    "sports ball",   "kite",          "baseball bat", "baseball glove",
    "skateboard",    "surfboard",    "tennis racket", "bottle",        "wine glass",   "cup",
    "fork",          "knife",        "spoon",         "bowl",          "banana",       "apple",
    "sandwich",      "orange",       "broccoli",      "carrot",        "hot dog",      "pizza",
    "donut",         "cake",         "chair",         "couch",         "potted plant", "bed",
    "dining table",  "toilet",       "tv",            "laptop",        "mouse",        "remote",
    "keyboard",      "cell phone",   "microwave",     "oven",          "toaster",      "sink",
    "refrigerator",  "book",         "clock",         "vase",          "scissors",     "teddy bear",
    "hair drier",    "toothbrush",
};

class TrtLogger final : public nvinfer1::ILogger {
public:
    void log(Severity severity, const char* msg) noexcept override {
        if (severity <= Severity::kWARNING) {
            std::cerr << "[TRT] " << msg << '\n';
        }
    }
};

struct Detection {
    int class_id;
    float conf;
    float x1;
    float y1;
    float x2;
    float y2;
};

std::string get_env_str(const char* name, const char* fallback) {
    const char* val = std::getenv(name);
    return (val && *val) ? std::string(val) : std::string(fallback);
}

int get_env_int(const char* name, int fallback) {
    const char* val = std::getenv(name);
    return (val && *val) ? std::atoi(val) : fallback;
}

float get_env_float(const char* name, float fallback) {
    const char* val = std::getenv(name);
    return (val && *val) ? static_cast<float>(std::atof(val)) : fallback;
}

class TcpBroadcaster {
public:
    explicit TcpBroadcaster(int port) : port_(port) {}

    ~TcpBroadcaster() { stop(); }

    bool start() {
        listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
        if (listen_fd_ < 0) return false;
        int opt = 1;
        ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = ::inet_addr("127.0.0.1");
        addr.sin_port = htons(static_cast<uint16_t>(port_));
        if (::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
            ::close(listen_fd_);
            listen_fd_ = -1;
            return false;
        }
        if (::listen(listen_fd_, 8) < 0) {
            ::close(listen_fd_);
            listen_fd_ = -1;
            return false;
        }
        running_.store(true);
        accept_thread_ = std::thread(&TcpBroadcaster::accept_loop, this);
        return true;
    }

    void stop() {
        running_.store(false);
        if (listen_fd_ >= 0) {
            ::shutdown(listen_fd_, SHUT_RDWR);
            ::close(listen_fd_);
            listen_fd_ = -1;
        }
        if (accept_thread_.joinable()) {
            accept_thread_.join();
        }
        std::lock_guard<std::mutex> lock(mu_);
        for (int fd : clients_) {
            ::close(fd);
        }
        clients_.clear();
    }

    bool has_clients() {
        std::lock_guard<std::mutex> lock(mu_);
        return !clients_.empty();
    }

    void broadcast(const void* data, size_t len) {
        std::lock_guard<std::mutex> lock(mu_);
        auto it = clients_.begin();
        while (it != clients_.end()) {
            if (!send_all(*it, static_cast<const uint8_t*>(data), len)) {
                ::close(*it);
                it = clients_.erase(it);
            } else {
                ++it;
            }
        }
    }

private:
    static bool send_all(int fd, const uint8_t* ptr, size_t len) {
        size_t sent = 0;
        while (sent < len) {
            ssize_t n = ::send(fd, ptr + sent, len - sent, MSG_NOSIGNAL);
            if (n <= 0) return false;
            sent += static_cast<size_t>(n);
        }
        return true;
    }

    void accept_loop() {
        while (running_.load()) {
            sockaddr_in cli{};
            socklen_t clilen = sizeof(cli);
            int cfd = ::accept(listen_fd_, reinterpret_cast<sockaddr*>(&cli), &clilen);
            if (cfd < 0) {
                if (!running_.load()) break;
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
                continue;
            }
            timeval tv{};
            tv.tv_sec = 0;
            tv.tv_usec = 200000;
            ::setsockopt(cfd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
            std::lock_guard<std::mutex> lock(mu_);
            clients_.push_back(cfd);
        }
    }

    int port_;
    int listen_fd_{-1};
    std::atomic<bool> running_{false};
    std::thread accept_thread_;
    std::mutex mu_;
    std::vector<int> clients_;
};

float iou_of(const Detection& a, const Detection& b) {
    float ix1 = std::max(a.x1, b.x1);
    float iy1 = std::max(a.y1, b.y1);
    float ix2 = std::min(a.x2, b.x2);
    float iy2 = std::min(a.y2, b.y2);
    float iw = std::max(0.0f, ix2 - ix1);
    float ih = std::max(0.0f, iy2 - iy1);
    float inter = iw * ih;
    float area_a = std::max(0.0f, a.x2 - a.x1) * std::max(0.0f, a.y2 - a.y1);
    float area_b = std::max(0.0f, b.x2 - b.x1) * std::max(0.0f, b.y2 - b.y1);
    float denom = area_a + area_b - inter;
    return denom > 0.0f ? (inter / denom) : 0.0f;
}

std::vector<Detection> decode_yolo_output(const float* out, int img_w, int img_h, float scale,
                                          int pad_x, int pad_y, float conf_thresh,
                                          float iou_thresh) {
    std::vector<Detection> candidates;
    candidates.reserve(64);

    for (int i = 0; i < kNumAnchors; ++i) {
        int best_cls = -1;
        float best_score = conf_thresh;
        for (int c = 0; c < kNumClasses; ++c) {
            float score = out[(4 + c) * kNumAnchors + i];
            if (score > best_score) {
                best_score = score;
                best_cls = c;
            }
        }
        if (best_cls < 0) continue;

        float cx = out[0 * kNumAnchors + i];
        float cy = out[1 * kNumAnchors + i];
        float bw = out[2 * kNumAnchors + i];
        float bh = out[3 * kNumAnchors + i];

        // Map letterboxed 320x320 coordinates back to original frame coordinates
        float x1 = (cx - 0.5f * bw - static_cast<float>(pad_x)) / scale;
        float y1 = (cy - 0.5f * bh - static_cast<float>(pad_y)) / scale;
        float x2 = (cx + 0.5f * bw - static_cast<float>(pad_x)) / scale;
        float y2 = (cy + 0.5f * bh - static_cast<float>(pad_y)) / scale;

        x1 = std::max(0.0f, std::min(static_cast<float>(img_w - 1), x1));
        y1 = std::max(0.0f, std::min(static_cast<float>(img_h - 1), y1));
        x2 = std::max(0.0f, std::min(static_cast<float>(img_w - 1), x2));
        y2 = std::max(0.0f, std::min(static_cast<float>(img_h - 1), y2));
        if (x2 <= x1 + 1.0f || y2 <= y1 + 1.0f) continue;

        candidates.push_back({best_cls, best_score, x1, y1, x2, y2});
    }

    std::sort(candidates.begin(), candidates.end(),
              [](const Detection& a, const Detection& b) { return a.conf > b.conf; });

    std::vector<Detection> kept;
    std::vector<bool> suppressed(candidates.size(), false);
    for (size_t i = 0; i < candidates.size(); ++i) {
        if (suppressed[i]) continue;
        kept.push_back(candidates[i]);
        for (size_t j = i + 1; j < candidates.size(); ++j) {
            if (suppressed[j]) continue;
            if (candidates[i].class_id == candidates[j].class_id &&
                iou_of(candidates[i], candidates[j]) > iou_thresh) {
                suppressed[j] = true;
            }
        }
    }
    return kept;
}

std::string build_ndjson(double ms, const std::vector<Detection>& dets) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2);
    oss << "{\"ms\":" << ms << ",\"detections\":[";
    for (size_t i = 0; i < dets.size(); ++i) {
        if (i > 0) oss << ',';
        const auto& d = dets[i];
        const char* label = (d.class_id >= 0 && d.class_id < kNumClasses) ? kCocoNames[d.class_id] : "unknown";
        oss << "{\"label\":\"" << label << "\",\"id\":" << d.class_id
            << ",\"conf\":" << d.conf << ",\"box\":["
            << static_cast<int>(std::round(d.x1)) << ','
            << static_cast<int>(std::round(d.y1)) << ','
            << static_cast<int>(std::round(d.x2)) << ','
            << static_cast<int>(std::round(d.y2)) << "]}";
    }
    oss << "]}\n";
    return oss.str();
}

}  // namespace

int main() {
    std::signal(SIGPIPE, SIG_IGN);

    const std::string engine_path =
        get_env_str("AMR_YOLO_ENGINE", "/home/tkiethuynh/amr/models/yolo26n-320-fp16.engine");
    const int cam_port = get_env_int("AMR_CAM_PORT", 5800);
    const int mjpeg_port = get_env_int("AMR_YOLO_MJPEG_PORT", 5801);
    const int json_port = get_env_int("AMR_YOLO_JSON_PORT", 5802);
    const int target_fps = std::max(1, get_env_int("AMR_YOLO_FPS", 5));
    const float conf_thresh = get_env_float("AMR_YOLO_CONF", 0.35f);
    const float iou_thresh = get_env_float("AMR_YOLO_IOU", 0.45f);

    std::ifstream ifs(engine_path, std::ios::binary | std::ios::ate);
    if (!ifs) {
        std::cerr << "Failed to open TensorRT engine: " << engine_path << '\n';
        return 1;
    }
    const size_t engine_size = static_cast<size_t>(ifs.tellg());
    ifs.seekg(0, std::ios::beg);
    std::vector<char> engine_bytes(engine_size);
    if (!ifs.read(engine_bytes.data(), static_cast<std::streamsize>(engine_size))) {
        std::cerr << "Failed to read TensorRT engine\n";
        return 1;
    }

    TrtLogger logger;
    nvinfer1::IRuntime* runtime = nvinfer1::createInferRuntime(logger);
    if (!runtime) return 1;
    nvinfer1::ICudaEngine* engine = runtime->deserializeCudaEngine(engine_bytes.data(), engine_size);
    if (!engine) return 1;
    nvinfer1::IExecutionContext* context = engine->createExecutionContext();
    if (!context) return 1;

    const size_t in_bytes = static_cast<size_t>(1) * 3 * kInputH * kInputW * sizeof(float);
    const size_t out_bytes = static_cast<size_t>(1) * (4 + kNumClasses) * kNumAnchors * sizeof(float);
    void* d_in = nullptr;
    void* d_out = nullptr;
    cudaStream_t stream = nullptr;
    if (cudaMalloc(&d_in, in_bytes) != cudaSuccess ||
        cudaMalloc(&d_out, out_bytes) != cudaSuccess ||
        cudaStreamCreate(&stream) != cudaSuccess) {
        std::cerr << "CUDA allocation failed\n";
        return 1;
    }

    int in_idx = engine->getBindingIndex("images");
    int out_idx = engine->getBindingIndex("output0");
    if (in_idx < 0) in_idx = 0;
    if (out_idx < 0) out_idx = 1;
    void* bindings[2]{};
    bindings[in_idx] = d_in;
    bindings[out_idx] = d_out;

    std::vector<float> h_in(static_cast<size_t>(3) * kInputH * kInputW);
    std::vector<float> h_out(static_cast<size_t>(4 + kNumClasses) * kNumAnchors);

    TcpBroadcaster mjpeg_srv(mjpeg_port);
    TcpBroadcaster json_srv(json_port);
    if (!mjpeg_srv.start() || !json_srv.start()) {
        std::cerr << "Failed to bind TCP output ports " << mjpeg_port << " / " << json_port << '\n';
        return 1;
    }

    std::mutex frame_mu;
    std::vector<uint8_t> latest_jpeg;
    uint64_t frame_seq = 0;
    std::atomic<bool> running{true};

    std::thread reader([&]() {
        std::vector<uint8_t> buf;
        buf.reserve(262144);
        uint8_t chunk[65536];
        while (running.load()) {
            int fd = ::socket(AF_INET, SOCK_STREAM, 0);
            if (fd < 0) {
                std::this_thread::sleep_for(std::chrono::seconds(1));
                continue;
            }
            sockaddr_in addr{};
            addr.sin_family = AF_INET;
            addr.sin_addr.s_addr = ::inet_addr("127.0.0.1");
            addr.sin_port = htons(static_cast<uint16_t>(cam_port));
            timeval rcv_tv{3, 0};
            ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &rcv_tv, sizeof(rcv_tv));

            if (::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
                ::close(fd);
                std::this_thread::sleep_for(std::chrono::seconds(1));
                continue;
            }
            buf.clear();
            while (running.load()) {
                ssize_t n = ::recv(fd, chunk, sizeof(chunk), 0);
                if (n <= 0) break;
                buf.insert(buf.end(), chunk, chunk + n);

                // Extract all complete JPEGs, retaining only the newest one
                size_t search_from = 0;
                std::vector<uint8_t> newest;
                while (true) {
                    const uint8_t soi_pat[2] = {0xFF, 0xD8};
                    const uint8_t eoi_pat[2] = {0xFF, 0xD9};
                    auto it_soi = std::search(buf.begin() + static_cast<ptrdiff_t>(search_from),
                                              buf.end(), soi_pat, soi_pat + 2);
                    if (it_soi == buf.end()) {
                        if (buf.size() > 262144) buf.clear();
                        break;
                    }
                    auto it_eoi = std::search(it_soi + 2, buf.end(), eoi_pat, eoi_pat + 2);
                    if (it_eoi == buf.end()) {
                        buf.erase(buf.begin(), it_soi);
                        break;
                    }
                    auto frame_end = it_eoi + 2;
                    newest.assign(it_soi, frame_end);
                    search_from = static_cast<size_t>(frame_end - buf.begin());
                }
                if (search_from > 0 && !newest.empty()) {
                    buf.erase(buf.begin(), buf.begin() + static_cast<ptrdiff_t>(search_from));
                    std::lock_guard<std::mutex> lock(frame_mu);
                    latest_jpeg = std::move(newest);
                    ++frame_seq;
                }
            }
            ::close(fd);
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }
    });

    std::cout << "amr_yolo_trt started (fps=" << target_fps << ", mjpeg=" << mjpeg_port
              << ", json=" << json_port << ")\n"
              << std::flush;

    uint64_t last_seq = 0;
    const auto period = std::chrono::milliseconds(1000 / target_fps);
    cv::Mat letterbox(kInputH, kInputW, CV_8UC3);
    cv::Mat resized;
    std::vector<uint8_t> out_jpeg;
    const std::vector<int> jpg_params = {cv::IMWRITE_JPEG_QUALITY, 75};

    while (running.load()) {
        auto loop_start = std::chrono::steady_clock::now();

        std::vector<uint8_t> jpeg;
        uint64_t seq = 0;
        {
            std::lock_guard<std::mutex> lock(frame_mu);
            if (frame_seq != last_seq && !latest_jpeg.empty()) {
                jpeg = latest_jpeg;
                seq = frame_seq;
            }
        }

        if (seq != 0) {
            last_seq = seq;
            cv::Mat bgr = cv::imdecode(jpeg, cv::IMREAD_COLOR);
            if (!bgr.empty()) {
                const float scale = std::min(static_cast<float>(kInputW) / bgr.cols,
                                             static_cast<float>(kInputH) / bgr.rows);
                const int new_w = static_cast<int>(std::round(bgr.cols * scale));
                const int new_h = static_cast<int>(std::round(bgr.rows * scale));
                const int pad_x = (kInputW - new_w) / 2;
                const int pad_y = (kInputH - new_h) / 2;

                cv::resize(bgr, resized, cv::Size(new_w, new_h), 0, 0, cv::INTER_LINEAR);
                letterbox.setTo(cv::Scalar(114, 114, 114));
                resized.copyTo(letterbox(cv::Rect(pad_x, pad_y, new_w, new_h)));

                const int plane = kInputH * kInputW;
                for (int y = 0; y < kInputH; ++y) {
                    const uint8_t* row = letterbox.ptr<uint8_t>(y);
                    for (int x = 0; x < kInputW; ++x) {
                        const int idx = y * kInputW + x;
                        h_in[0 * plane + idx] = row[x * 3 + 2] * (1.0f / 255.0f);  // R
                        h_in[1 * plane + idx] = row[x * 3 + 1] * (1.0f / 255.0f);  // G
                        h_in[2 * plane + idx] = row[x * 3 + 0] * (1.0f / 255.0f);  // B
                    }
                }

                auto t0 = std::chrono::steady_clock::now();
                cudaMemcpyAsync(d_in, h_in.data(), in_bytes, cudaMemcpyHostToDevice, stream);
                context->enqueueV2(bindings, stream, nullptr);
                cudaMemcpyAsync(h_out.data(), d_out, out_bytes, cudaMemcpyDeviceToHost, stream);
                cudaStreamSynchronize(stream);
                auto t1 = std::chrono::steady_clock::now();
                double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

                auto dets = decode_yolo_output(h_out.data(), bgr.cols, bgr.rows, scale, pad_x,
                                               pad_y, conf_thresh, iou_thresh);

                if (json_srv.has_clients()) {
                    std::string line = build_ndjson(ms, dets);
                    json_srv.broadcast(line.data(), line.size());
                }

                if (mjpeg_srv.has_clients()) {
                    for (const auto& d : dets) {
                        cv::Rect box(cv::Point(static_cast<int>(d.x1), static_cast<int>(d.y1)),
                                     cv::Point(static_cast<int>(d.x2), static_cast<int>(d.y2)));
                        cv::rectangle(bgr, box, cv::Scalar(0, 220, 0), 2);
                        std::ostringstream lbl;
                        lbl << kCocoNames[d.class_id] << ' ' << std::fixed << std::setprecision(2)
                            << d.conf;
                        cv::putText(bgr, lbl.str(), cv::Point(box.x, std::max(14, box.y - 5)),
                                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 1);
                    }
                    std::ostringstream hud;
                    hud << "yolo26n " << std::fixed << std::setprecision(1) << ms << "ms";
                    cv::putText(bgr, hud.str(), cv::Point(8, 22), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                                cv::Scalar(0, 255, 255), 2);

                    if (cv::imencode(".jpg", bgr, out_jpeg, jpg_params)) {
                        std::ostringstream hdr;
                        hdr << "--yoloframe\r\nContent-Type: image/jpeg\r\nContent-Length: "
                            << out_jpeg.size() << "\r\n\r\n";
                        const std::string hstr = hdr.str();
                        std::vector<uint8_t> pkt;
                        pkt.reserve(hstr.size() + out_jpeg.size() + 2);
                        pkt.insert(pkt.end(), hstr.begin(), hstr.end());
                        pkt.insert(pkt.end(), out_jpeg.begin(), out_jpeg.end());
                        pkt.push_back('\r');
                        pkt.push_back('\n');
                        mjpeg_srv.broadcast(pkt.data(), pkt.size());
                    }
                }
            }
        }

        std::this_thread::sleep_until(loop_start + period);
    }

    running.store(false);
    if (reader.joinable()) reader.join();
    mjpeg_srv.stop();
    json_srv.stop();
    cudaStreamDestroy(stream);
    cudaFree(d_in);
    cudaFree(d_out);
    context->destroy();
    engine->destroy();
    runtime->destroy();
    return 0;
}
