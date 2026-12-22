CXX := g++
CXXFLAGS := -O2 -std=c++17 -Wall -Wextra
INCLUDES := -I/usr/local/cuda/include -I/usr/include/opencv4
LIBS := -L/usr/local/cuda/lib64 -lnvinfer -lcudart -lopencv_core -lopencv_imgproc -lopencv_imgcodecs -lpthread

all: amr_yolo_trt

amr_yolo_trt: amr_yolo_trt.cpp
	$(CXX) $(CXXFLAGS) $< $(INCLUDES) $(LIBS) -o $@

clean:
	rm -f amr_yolo_trt
