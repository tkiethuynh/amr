# Bộ test vừa (fit-test) — AMR

In thử nhanh để kiểm tra các chỗ khớp quan trọng trước khi in hết các chi
tiết PETG lớn. Bộ này chỉ để test, không phải chi tiết thật của robot.

## File in

Mở 1 trong 2 file này trong Bambu Studio (chỉ cần 1 file, in 1 lần là xong
cả 9 miếng đã tối ưu nhẹ/nhanh trên cùng 1 bàn in, cao tối đa `11.0 mm`):

| File | Dùng khi nào |
| ---- | ------------ |
| `cad/3mf/fit_test_plate_bambu.3mf` | **Dùng file này trước.** Đây là file project của Bambu Studio, đã cài sẵn các thông số in bên dưới. |
| `cad/3mf/fit_test_plate.3mf` | File 3MF thường, chỉ có hình học, không có thông số in. Dùng khi file Bambu không mở được — khi đó tự chỉnh thông số theo bảng bên dưới. |

Cả 9 miếng nằm trên 1 bàn in, kích thước bàn in thực tế 173.0 × 172.5 mm (vừa
khổ 180 × 180 mm của A1 mini, cao tối đa `11.0 mm` — đã bỏ `#8 fit_test_stack` & `#10 fit_test_spacer` và khoét rỗng 4 tấm phẳng lớn để tiết kiệm >50% nhựa và ~70% thời gian in). Không cần support hay brim cho miếng nào.

> Lưu ý: file Bambu chưa được kiểm tra mở thật trong Bambu Studio (trên máy
> chủ không có Bambu Studio). File này dùng tên thông số Bambu Studio 2.x
> (`wall_loops`, `top_shell_layers`, `bottom_shell_layers`,
> `sparse_infill_density` là chuỗi `"10%"`) và đã mở rộng lên 90 thông số — nhưng đó
> vẫn chỉ là kiểm tra bằng máy (unzip + đọc lại JSON), KHÔNG phải kiểm tra
> mở thật trong Studio. Nếu Bambu Studio báo lỗi hoặc không nhận thông số thì
> dùng file 3MF thường và chỉnh thông số theo bảng bên dưới — chỉ mất 30 giây.

## Thông số in (đã cài sẵn trong file Bambu)

| Thông số | Giá trị |
| -------- | ------- |
| Máy in | Bambu Lab A1 mini, đầu in 0.4 mm |
| Nhựa | PETG R3D, 1 màu (không dùng AMS / nhiều màu) |
| Đầu in (nozzle) | 250 °C |
| Bàn in (bed) | 70 °C |
| Lớp in (layer height) | 0.20 mm (lớp đầu `0.20 mm`) |
| Wall generator | Arachne |
| Infill | 10%, gyroid |
| Thành (wall loops) | 2 |
| Lớp trên / lớp dưới | 4 / 4 (`0.8 mm`) |
| Brim | Không cần (`no_brim` — cả 9 miếng đều phẳng, cao tối đa `11.0 mm`) |
| Support | Không dùng |

**Lưu ý (v3.1):** thông số trên chỉ dùng cho **tấm fit-test** (miếng test, không chịu tải). In khung thật (tub / deck / crown / spacer / shim) dùng **`0.20 mm` layer, `Arachne`, 3 wall loops, 4 top / 4 bottom shells, infill 20% gyroid** (xem `cad/README.md`) — vì tổng khối lượng `1,57 kg` (`~965 g` tải trên khung `605 g`, gấp `3,2×` tải trọng danh định `300 g` của khung). Đừng in khung ở 10% / 2 loops rồi cho rằng đã đủ chắc; kiểm tra độ võng (flex test, `docs/ASSEMBLY.md`) phải chạy lại ở thông số mới.

Nhiệt độ lấy theo profile Generic PETG của Bambu Studio (255 °C / 70 °C),
đặt 250 °C là mức cao nhất của khoảng 240–250 °C cho PETG R3D (R3D chưa
có profile riêng trong Bambu Studio — nếu trên cuộn nhựa của bạn ghi nhiệt
độ khác thì theo cuộn nhựa đó). Bàn in 70 °C dùng cho tấm PEI nhám.

Ước tính nhựa: **37.6 cm³** thể tích đặc (~**42.6 g** khi in 10% gyroid + shells, ±25% — giảm 53% thể tích nhựa và 76% số lớp so với bản 11 miếng; Bambu Studio sẽ hiện số gam và thời gian chính xác sau khi bấm Slice).

## Từng miếng test — đo cái gì, thế nào là đạt

Dùng thước kẹp đo sau khi in xong. Ghi lại số đo thật và gửi lại để chỉnh
thiết kế.

### 1. Khay STC — `fit_test_stc_tray` (43.6 × 30.0 × 7.5 mm)

- **Test cái gì:** mạch STC-A0317-R01 có vừa khay trên crown không.
- **Kích thước đúng:** khay trong 40.0 × 21.2 mm, tường dày 1.8 mm, cao
  4.5 mm, đế dày 3.0 mm, 4 thanh đỡ cao 1.5 mm, và 2 rãnh luồn dây rút
  4.5 × 2.2 mm xuyên qua đế (đúng như trên crown thật — miếng test cũ bỏ
  sót 2 rãnh này; đế test rộng 30.0 mm để chứa vừa 2 rãnh (bản cũ 28.0 mm
  để rãnh chỉ cách mép đế 1.2 mm; 30.0 mm cho 2.2 mm).
- **Đo:** đặt mạch STC thật vào khay, luồn 1 dây rút qua 2 rãnh.
- **Lưu ý:** tường khay hạ từ 5.0 xuống 4.5 mm (blind round 5 m3) để đỉnh
  tường cách mạch dưới của LiDAR 1.0 mm thay vì 0.5 mm; tường vẫn cao hơn
  mặt mạch STC 1.4 mm nên mạch vẫn được giữ.
- **Đạt:** mạch vào vừa: PCB thừa **1.0 mm mỗi đầu** (PCB dài 38.0 mm đo
  bằng thước kẹp), đầu nối đi qua đầu đông mở của khay — mạch thật dài
  40.1 mm tổng nên **0.0 mm thừa theo tổng chiều dài, đúng như thiết kế** —
  và 0.6 mm mỗi bên. Nếu mạch không vào được hoặc lắc quá
  nhiều thì đo lại chiều dài khay và báo số đo.

### 2. Khay buck — `fit_test_bucks` (74.0 × 62.0 × 6.5 mm)

- **Test cái gì:** cả 2 mạch hạ áp (`XH-M249` và VOKTTA `LM2596S`) có lọt chuẩn vào hệ 4 vách định vị `3.5 mm` của từng mạch và luồn dây rút ngang qua eo phẳng của mạch (không đè lên đầu giắc, tụ hóa SMD hay biến trở) không.
- **Kích thước đúng:** sàn phẳng dày `3.0 mm` đúng như sàn `exo_lower_tub`:
  - **Buck #1 (`XH-M249`, `65.0 × 27.7 mm`):** 4 vách định vị thả thẳng cao **`3.5 mm`** (`Z = 3.0..6.5 mm`, bản sao 1:1 từ tub; lót tấm đệm silicone `2.0 mm` dưới đáy mạch) + **2 rãnh luồn dây rút ngang `4.5 × 2.2 mm`** tại `X_local = -22.5 mm` (tương ứng `X = 30.0 mm` trên tub — lùi sau cọc vít đầu ra `7.5 mm` và trước tụ lọc).
  - **Buck #2 (VOKTTA `LM2596S`, `43.5 × 21.0 mm`):** bản sao 1:1 của **đủ 4 vách định vị cao `3.5 mm`** (cả 4 phía: tây, nam, bắc-tây/bắc-đông, và **vách đông sát mép**) xoay `-90°` trên tấm test + **1 rãnh luồn dây rút ngang `4.5 × 2.2 mm` tại `(+29.8, -5.20)` kết hợp vòng qua mép ngoài `Y = -31.0 mm`** để kiểm tra độ khít khay 4 vách và vòng dây rút (trên `exo_lower_tub` thật, dây rút ngang Buck #2 đi tại `Y = -7.2 mm` vắt qua cuộn cảm `CD127` mát gần tâm mạch qua rãnh `EXO_TUB_FRONT_SLOT` và vòng mép `X = 126.5 mm`, tránh xa IC `LM2596S` nóng, tụ hóa, biến trở `3296W` và pad hàn `IN+/IN-`).
- **Đo:** lót tấm silicone `2.0 mm` dưới mỗi mạch, thả thẳng cả 2 mạch vào 2 bộ vách `3.5 mm`, luồn 1 dây rút ngang cho từng mạch.
- **Đạt:** cả 2 mạch nằm khít giữa 4 vách không trượt ngang dọc, dây rút kéo mạch ép sát vào vách chặn và không chạm tụ/cuộn cảm/biến trở. Nếu lệch thì đo mạch thật và báo số đo.

### 3. Bu lông M3 / insert đồng — `fit_test_m3_insert` (26 × 12 × 11.0 mm)

- **Test cái gì:** lỗ bu lông M3 và lỗ ép insert đồng có đúng không — ở CẢ
  2 cỡ trụ thật.
- **Kích thước đúng:** lỗ xuyên Ø3.2 mm, lỗ ép insert Ø4.0 mm sâu 8.0 mm,
  khối 9.0 × 9.0 mm (trụ tầng dưới, tường 2.5 mm) VÀ khối 8.0 × 8.0 mm
  (trụ mái, tường 2.0 mm — chỗ chật nhất, miếng test cũ không test).
  Insert đồng M3: ngoài Ø4.2 mm, dài 8.0 mm. Bu lông: M3 × 45 (tầng dưới) /
  M3 × 40 (tầng trên).
- **Kích thước đúng (sửa):** đế 26 × 12 mm cho viền 1.5 mm quanh khối ở
  mọi phía (bản cũ 26 × 11 mm chỉ có viền 1.0 mm theo Y nên câu "≥1.5 mm
  mọi phía" là sai — đã sửa, blind round 5 m5).
- **Đo:** ép insert đồng thật vào từng lỗ Ø4.0 (cả khối 9×9 và khối 8×8)
  cho tới khi chạm đáy lỗ — mặt insert phải **ngang mặt khối (0.0 mm)**
  (đo bằng thước kẹp). Insert ép chưa tới đáy là chưa đủ sâu (vòng 8:
  insert dài 8.0 mm lấp đầy lỗ sâu 8.0 mm — trước đây insert 5.0 mm
  nằm sâu 3.0 mm dưới mặt khối). Rồi xỏ bu lông M3 qua.
- **Đạt:** insert ép vào chặt ở CẢ 2 khối, không lỏng, không nứt khối nhựa
  (đặc biệt khối 8×8 tường chỉ 2.0 mm); insert ngồi ngang mặt khối;
  bu lông M3 xỏ qua được và vặn vào insert được.
- **Lưu ý:** miếng này in **lật ngược** so với chi tiết thật (lỗ insert
  hướng lên trên) để in được mà không cần support. Độ vừa thì giống hệt.

### 4. Công tắc gạt 15 A `E-TEN1021` & rãnh cánh — `fit_test_kcd11` (60.0 × 20.0 × 3.0 mm)

- **Test cái gì:** cổ ren `M12 × 0.75` của công tắc gạt công suất **`E-TEN1021` / `KN3C-101` (`15 A`, 2 chân vít)** có lọt vừa lỗ trên cánh `+Y` của tub v3.1 không, cùng cặp rãnh dây rút giắc sạc `DC5521` và 4 rãnh dây rút hộp cầu chì `10 A MINI`.
- **Kích thước đúng:** tấm `60.0 × 20.0 × 3.0 mm` có lỗ tròn **`Ø12.2 mm`** tại `(+16.0, +1.0)` (viền nhựa quanh lỗ dày `3.9 mm`; trên cánh `+Y` thật lỗ nằm tại `(65.0, +66.0)` với gờ mép ngoài `2.40 mm` và khoang mở `22.0 mm` cho cờ lê `14 mm`); bên trái là cặp rãnh dây rút `DC5521` (`2.2 × 4.5 mm`, tương ứng `X = 59.0 / 70.0`) và 4 rãnh dây rút hộp cầu chì `10 A MINI` (`4.5 × 2.2 mm`, đồng bộ từ `FUSE_ZIP_SLOTS`).
- **Đo:** xỏ cổ ren `M12` của công tắc `E-TEN1021` qua lỗ `Ø12.2 mm`, siết thử tán lục giác `14 mm` ở mặt trên, và luồn thử dây rút qua các rãnh `DC5521` / cầu chì.
- **Đạt:** cổ ren `M12` lọt êm không phải giũa, tán `14 mm` siết phẳng chắc chắn. *(Công tắc bập bênh nhỏ `KCD11` theo xe và bo MOSFET đã bỏ hoàn toàn ở v3.1.)*

### 5. Lỗ chân & khe 7-pin LiDAR — `fit_test_lidar_legs` (80 × 74 × 3.0 mm)

- **Test cái gì:** 4 lỗ bắt chân của RPLIDAR A1M8-R5 có đúng khoảng cách không — CẢ 2 cặp VÀ khoảng cách giữa 2 cặp — **cùng lúc với khe `7-pin` `LIDAR_7PIN_SLOT`** phía dưới mạch LiDAR.
- **Kích thước đúng:** 4 lỗ Ø2.7 mm (lỗ bắt vít M2.5): cặp trước cách nhau
  **56.0 mm**, cặp sau cách nhau **40.0 mm**, và 2 cặp cách nhau **70.0 mm**
  (tâm cặp trước X = 86.0, tâm cặp sau X = 16.0); mở rộng lên `80.0 × 74.0 × 3.0 mm` (tâm `(0, 3.0)`) để cắt kèm đúng khe **`LIDAR_7PIN_SLOT` (`27.6 × 15.0 mm`, `R 2.5`)** tại tọa độ tương đối `(0.4, 28.0)`.
- **Nguồn:** SLAMTEC RPLIDAR A1M8 Datasheet v2.4, Fig. 5-2 (tr. 17): cặp trước 56.0, cặp sau 40.0, hàng trước cách tâm turret 28.0, hàng sau cách tâm 42.0 về phía đối diện → khoảng cách 2 cặp 28.0 + 42.0 = 70.0.
- **Đo:** cắm giắc `5264-7` vào header `5267-7A` của RPLIDAR thật trước rồi đặt cả 4 chân LiDAR (hoặc 4 vít M2.5) qua 4 lỗ cùng lúc; đo khoảng cách tâm cặp trước – cặp sau bằng thước kẹp (phải là 70.0 mm).
- **Đạt:** cả 4 chân/vít vào được cùng lúc không phải ép, và đầu cắm 7-pin + chốt khóa lọt qua khe `27.6 × 15.0 mm` không cạ thành nhựa.
- **Chân LiDAR (blind round 5 m4):** chân LiDAR được giả định là loại
  male-female M2.5 — đầu dưới có chấu ren M2.5 dài 5.0 mm xuyên qua lỗ
  Ø2.7 trên crown (chấu này đã được vẽ vào CAD). Đẩy chấu ren của từng
  chân thật qua lỗ Ø2.7 ở đây: nếu chấu không qua được thì lỗ trên crown
  cũng không qua được. Nếu chân của bạn KHÔNG có chấu ren (loại
  female-female 2 đầu) thì dùng cách dự phòng: bắt vít M2.5×8 từ dưới
  crown lên (xem docs/ASSEMBLY.md) — và báo lại loại chân của bạn.

### 6. Rãnh Jetson — `fit_test_jetson` (68 × 102 × 3.0 mm)

- **Test cái gì:** 4 rãnh bắt Jetson Nano 2GB trên deck có đúng vị trí không
  — đặc biệt là vị trí theo X.
- **Kích thước đúng:** 4 rãnh ở X = 22.0 / 80.0 mm (cách nhau 58.0 mm),
  Y = ±43.0 mm, dài 9.8 mm theo Y, rộng 2.8 mm — đúng như rãnh trên deck
  thật. Nguồn gốc kích thước lỗ của P3542 KHÔNG có trích dẫn trong
  repo/tài liệu nên test bằng miếng này thay vì trích dẫn (blind round 5 m7).
- **Đo:** đặt Jetson thật lên miếng, 4 chân đế M2.5 phải lọt vào 4 rãnh cùng lúc.
- **Đạt:** cả 4 chân đều vào được cùng lúc, không phải ép. Nếu khoảng cách
  X sai thì KHÔNG được in deck.

### 7. Rãnh LM18200 — `fit_test_lmd` (64 × 44 × 3.0 mm)

- **Test cái gì:** 4 rãnh chéo bắt mạch LM18200 có đúng bước lỗ không.
- **Kích thước đúng:** 4 rãnh chéo 45° (6.8 × 3.3 mm) ở bước 49.4 × 29.1 mm
  (đo bằng thước kẹp 2026-12-01 — vòng 6: miếng cũ test sai bước CAD
  52.5 × 28.5 mm) — đúng như rãnh trên tub thật.
- **Đo:** đặt mạch LM18200 thật lên miếng, 4 lỗ bắt vít phải nằm trên 4 rãnh
  cùng lúc.
- **Đạt:** cả 4 lỗ đều khớp rãnh, không phải ép.

### 8. Bu lông stack ở chiều cao thật — `fit_test_stack` (26 × 12 × 46.0 mm)

- **Test cái gì:** bu lông M3 bán ren tiêu chuẩn (`ISO 4762` `M3 × 45` / `M3 × 40`) có ăn ren chuẩn vào insert đồng ở cuối trụ ở đúng chiều cao stack thật không (tầng dưới **46.0 mm**, tầng trên **41.5 mm**).
- **Kích thước đúng:** chiều cao **TỔNG từ mặt đáy `Z = 0` (đã gồm đế nối `3.0 mm`)** là **`46.0 mm`** (trụ `9×9 mm`, lỗ xuyên Ø3.2 dài `38.0 mm` + lỗ insert Ø4.0 sâu `8.0 mm` ở đỉnh) và **`41.5 mm`** (trụ `8×8 mm`, lỗ xuyên Ø3.2 dài `33.5 mm` + lỗ insert Ø4.0 sâu `8.0 mm` ở đỉnh).
- **Đo:** ép insert đồng vào từng lỗ Ø4.0 trên đỉnh cho tới khi bằng mặt đỉnh, sau đó **xỏ bu lông `M3 × 45` (trụ cao) và `M3 × 40` (trụ thấp) từ MẶT ĐÁY (`Z = 0`) lên qua lỗ xuyên Ø3.2 rồi vặn vào insert ở đầu kia** (mô phỏng 1:1 khớp siết trên khung thật, hoạt động tốt với bu lông bán ren tiêu chuẩn). Đo độ thụt của đầu bu lông so với mặt đỉnh trụ bằng thước kẹp: trụ dưới thụt vào **`1.0 mm`** (ăn ren `7.0 mm`, không thò ra ngoài); trụ trên thụt vào **`1.5 mm`** (ăn ren `6.5 mm`).
- **Đạt:** bu lông vặn trơn không kẹt phần thân trơn, đầu bu lông áp sát mặt đáy `Z = 0`, độ thụt đúng `1.0 / 1.5 mm` (±0.5 mm). Do not substitute bolt lengths: M3 × 45 lower / M3 × 40 upper per `docs/ASSEMBLY.md`.
- **Lưu ý:** 2 trụ cao `46.0 / 41.5 mm`, `fit_test_plate_bambu.3mf` đã bật sẵn brim `outer_only` 4 mm riêng cho miếng này (cùng với `#10 fit_test_spacer`) — nếu tự cắt bằng file `fit_test_plate.3mf` thường thì bật outer brim 4 mm cho miếng `#8` và `#10`.

### 9. Lưới bánh răng — `fit_test_gear` (26 × 12 × 3.0 mm)

- **Test cái gì:** khoảng cách tâm 16.6 mm giữa trục motor và trục bánh xe
  có đúng không (lưới bánh răng 54T/12T phụ thuộc vào số này).
- **Lịch sử (vòng 18, 2026-12-02):** số cũ 14.0 mm là ĐO SAI — miếng này là
  miếng DUY NHẤT trong 10 miếng rớt khi test phần cứng; Liam đo lại bằng
  thước kẹp ngang cặp bánh răng đang ăn khớp: 33.8 mm, trừ (27.7+6.7)/2 =
  17.2 mm, ra 16.6 mm. Đây là chuẩn m0.5 (tâm lý thuyết 16.5 mm + 0.1 mm
  độ rơ). Miếng cũ 14.0 mm đã bỏ đi cùng 9 miếng kia (Liam vứt hết
  2026-12-02); chỉ in lại miếng này theo số mới.
- **Kích thước đúng:** 2 lỗ ở (±8.3, 0) — cách nhau 16.6 mm, nhưng 2 lỗ
  KHÁC đường kính (vòng 13, AGY C12): lỗ **Ø2.5 mm ở +8.3** cho trục motor
  (rộng hơn trục Ø2.3 mm 0.1 mm mỗi bên) và lỗ **Ø4.2 mm ở −8.3** cho trục
  bánh xe (rộng hơn trục Ø4.0 mm 0.1 mm mỗi bên). Trục motor RS365 là Ø2.3 mm
  theo bản vẽ `motor_dimensions.png` — lỗ Ø4.2 cũ + chốt Ø4.0 không giữ được
  bánh nhỏ 12T thật (lỗ trong của nó chỉ Ø2.3 mm). Cả 2 lỗ vẫn nằm trong
  miếng 26 mm: lỗ trục −10.4..−6.2, lỗ motor 7.05..9.55 (mép miếng ±13.0).
- **Đo:** luồn chốt **Ø2.3 mm** (chuôi mũi khoan 2.3 mm) qua lỗ +8.3 và chốt
  **Ø4.0 mm** (bu lông M4 cũng được) qua lỗ −8.3, gắn bánh nhỏ 12T thật
  (đường kính đỉnh 6.7 mm) lên chốt 2.3 mm và bánh răng 54T thật (đỉnh
  27.7 mm) lên chốt 4.0 mm, rồi xoay bằng tay — xoay trơn là đạt. Nếu bánh nhỏ
  không tháo được khỏi trục motor thì lưới đã chứng minh được bằng cách xoay
  tay trên xe; miếng này khi đó chỉ để đo khoảng cách tâm (đo 16.6 mm giữa
  2 tâm lỗ bằng thước kẹp).
- **Đạt:** xoay trơn, không kẹt, không rơ.

### 10. Đế chặn sau — `fit_test_spacer` (20 × 12 × 14.0 mm)

- **Test cái gì:** miếng đệm sau (rear spacer) có in đúng không — lỗ Ø3.2 có
  thông không, đế 6×9 mm có đúng kích thước không, và trụ stadium bo tròn
  có in chắc được không (mỗi miếng chịu tải nén dưới `M3 × 45`).
- **Kích thước đúng:** đế 20 × 12 × 3.0 mm, gờ đế 6.0 × 9.0 × 1.0 mm, đoạn
  **trụ stadium bo tròn 6.0 × 8.0 mm (`R 2.8 mm`, thành Y dày `2.4 mm`)** cao
  10.0 mm trên gờ đế (đoạn ngắn của trụ thật cao `35.0 mm` — chiều cao thật do
  `EXO_REAR_SPACER_H` trong CAD quyết định, không phải sai số in, nên miếng
  này chỉ test 10 mm), lỗ xuyên Ø3.2 mm suốt 14.0 mm. (`fit_test_plate_bambu.3mf` đã bật sẵn brim `outer_only` 4 mm cho miếng này.)
- **Đo:** luồn bu lông `M3 × 45` thật qua lỗ — phải đi qua tự do, không kẹt;
  đo gờ đế 6.0 × 9.0 mm và tiết diện 6.0 × 8.0 mm bằng thước kẹp; kiểm tra thành trụ không bị vỡ/mẻ.
- **Đạt:** bu lông M3 đi qua tự do, gờ đế đúng 6.0 × 9.0 mm (±0.3 mm),
  trụ đứng thẳng, không nứt. Nếu lỗ in bị bó thì doa lại lên Ø3.2 mm và
  báo kích thước in thực tế — đừng cố ép bu lông.

### 11. Bước lỗ khung kim loại NO. 1 — `fit_test_no1_pitch` (18.0 × 36.5 × 3.0 mm)

- **Test cái gì:** bước lỗ tương đối từ lỗ bulkhead sau `(35.0, -44.0)` trên khung kim loại `NO. 1` tới **rãnh mid-outboard `exo_lower_tub`** (`EXO_TUB_MID_SLOT_X = 61.2, Y = -39.35`, dài `8.0 × 3.3 mm` bao phủ các biến thể `87 mm` / `100 mm` / `62.80 mm` của `NO. 1`), trước khi in toàn bộ `exo_lower_tub`.
- **Đo:** áp coupon lên mặt trên tấm `NO. 1` trần và luồn đồng thời 2 ốc M3 qua lỗ tròn sau `(35.0, -44.0)` và lỗ `NO. 1` mid-outboard `(59.44, -39.35)`.
- **Đạt:** cả 2 ốc M3 rơi thẳng qua coupon + `NO. 1` cùng lúc không cần doa. Nếu lệch X quá phạm vi rãnh `58.85..63.55 mm`, đo vị trí lỗ mid-outboard trên tấm `NO. 1` thật và báo lại trước khi in tub.

## Những gì bộ test KHÔNG kiểm tra được

- **Hộp cầu chì 10 A:** kích thước thật của hộp chưa đo được (mục M1 vòng 4)
  nên không có miếng test vừa hộp — miếng KCD11 đã test đúng vị trí 2 cặp
  rãnh dây rút của hộp. Đo hộp thật rồi báo số đo.
- **Khe hở nắp motor 5.90 mm (v3):** bộ test không đo được khe này (v3 đã nâng đáy tub lên +5.0 mm nên khe hở thực tế là 5.90 mm, rộng rãi trên nắp motor thật).
- **Khoảng cách trụ trước – mép tub (minor m1 vòng 5):** 2.40 mm là số của
  bản vẽ, build kiểm tra bằng `Tub_front_pillar_to_outline` — đo lại trên
  tub đã in nếu nghi ngờ.
- **Khoảng cách giữa 2 mạch buck (vòng 6):** miếng buck test kích thước
  từng khu vực riêng; trên tub thật Buck #2 đã dời sang mũi đông, xoay 90°
  (tích hợp vòng 6), cách Buck #1 18.0 mm theo X — vấn đề chồng 3.70 mm đã
  được giải quyết, không còn là vấn đề mở.
- **Điện áp đầu ra Buck #2 (VOKTTA `LM2596S`):** bộ test chỉ kiểm tra cơ khí — trước khi nối servo `MG996R`, **bắt buộc** cấp nguồn 12 V không tải cho `LM2596S` và vặn biến trở tinh chỉnh xanh ngược chiều kim đồng hồ về đúng **`5.00 V`** trên đồng hồ đo (mạch xuất xưởng thường để gần 12 V sẽ làm cháy servo).
- **Khe giắc JST encoder tới Buck #1 (`1.13 mm`):** trên v3.1 mạch `XH-M249` thả thẳng từ trên xuống vào 4 vách `3.5 mm` và cố định bằng 1 dây rút ngang ở `X = 30.0` nên tháo/lắp thẳng đứng không cần trượt ngang qua giắc JST; lấy nguồn `5 V` ra từ **cọc vít 2 chân phía `-Y`** (nằm giữa khe thoáng `11.7 mm` của 2 giắc encoder), tuyệt đối không cắm đầu USB-A thẳng vào cổng USB-A hướng tây.
- **Khe IMU↔LMD 0.30 mm:** bộ test không đo được khe này — kiểm tra bằng lá
  căn khi lắp theo `docs/ASSEMBLY.md` (mục OPEN), không phải bằng miếng test.
- **Khe gờ cánh↔LMD phải 0.30 mm:** bộ test không đo được khe này — đo lại
  trên tub đã in nếu nghi ngờ.
- **Độ sâu lỗ lõm (counterbore) đế chặn sau 1.5 mm:** không có miếng test
  nào cắt lỗ lõm — nếu lỗ lõm in nông hơn 1.0 mm thì đầu bu lông đội lên
  1.0 mm, chiều dài ăn ren vào đai ốc còn 2.0 mm (từ 2.4 mm); đo độ sâu lỗ
  lõm trên tub đã in bằng thước kẹp.
- **Lông đền đệm NO. 23 (`exo_no23_shim_8mm`, 6×):** không cần miếng fit-test riêng — kiểm tra thẳng 6 lông đền PETG `Ø7.0 × Ø3.2 × 8.0 mm` đặt trên đầu 6 trụ đồng `NO. 23` trước khi siết tub (`exo_mosfet_cover` đã bỏ hoàn toàn ở v3.1).

## Gửi feedback lại như thế nào

Với mỗi miếng, gửi lại:

1. Đạt hay không đạt (theo tiêu chí trên).
2. Số đo thật bằng thước kẹp (ví dụ: khay STC đo được 39.8 mm thay vì 40.0 mm).
3. Ảnh chụp chỗ không vừa (nếu có).

Mình sẽ chỉnh lại CAD theo số đo thật của bạn rồi mới in bản chính.
