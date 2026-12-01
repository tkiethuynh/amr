# Bộ test vừa (fit-test) — AMR

In thử nhanh để kiểm tra các chỗ khớp quan trọng trước khi in hết các chi
tiết PETG lớn. Bộ này chỉ để test, không phải chi tiết thật của robot.

## File in

Mở 1 trong 2 file này trong Bambu Studio (chỉ cần 1 file, in 1 lần là xong
cả 8 miếng trên cùng 1 bàn in):

| File | Dùng khi nào |
| ---- | ------------ |
| `cad/3mf/fit_test_plate_bambu.3mf` | **Dùng file này trước.** Đây là file project của Bambu Studio, đã cài sẵn các thông số in bên dưới. |
| `cad/3mf/fit_test_plate.3mf` | File 3MF thường, chỉ có hình học, không có thông số in. Dùng khi file Bambu không mở được — khi đó tự chỉnh thông số theo bảng bên dưới. |

Cả 8 miếng nằm trên 1 bàn in, kích thước bàn in thực tế 173 × 169 mm (vừa
khổ 180 × 180 mm của A1 mini). Không cần support cho miếng nào.

> Lưu ý: file Bambu chưa được kiểm tra mở thật trong Bambu Studio (trên máy
> chủ không có Bambu Studio). File này dùng tên thông số Bambu Studio 2.x
> (`wall_loops`, `top_shell_layers`, `bottom_shell_layers`,
> `sparse_infill_density` là số) và đã mở rộng lên ~95 thông số — nhưng đó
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
| Lớp in (layer height) | 0.3 mm |
| Infill | 10%, gyroid |
| Thành (wall loops) | 2 |
| Lớp trên / lớp dưới | 3 / 3 |
| Support | Không dùng |

Nhiệt độ lấy theo profile Generic PETG của Bambu Studio (255 °C / 70 °C),
đặt 250 °C là mức cao nhất của khoảng 240–250 °C cho PETG R3D (R3D chưa
có profile riêng trong Bambu Studio — nếu trên cuộn nhựa của bạn ghi nhiệt
độ khác thì theo cuộn nhựa đó). Bàn in 70 °C dùng cho tấm PEI nhám.

Ước tính nhựa: khoảng **59 g** (±25% — đây là ước tính, không phải số của
máy slicer; Bambu Studio sẽ hiện số gam và thời gian chính xác sau khi bạn
bấm Slice). Thời gian in không ước tính được ở đây, Bambu Studio sẽ hiện
sau khi Slice.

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
- **Đạt:** mạch vào vừa, còn thừa **1.0 mm mỗi đầu** (mạch dài 38.0 mm đo
  bằng thước kẹp) và 0.6 mm mỗi bên. Nếu mạch không vào được hoặc lắc quá
  nhiều thì đo lại chiều dài khay và báo số đo.

### 2. Khe buck — `fit_test_bucks` (60 × 50 × 3.0 mm)

- **Test cái gì:** 2 mạch buck có vừa khe không, và cách giữ bằng đệm VHB +
  dây rút có làm được không.
- **Kích thước đúng:** khe XL4015 55.0 × 23.5 mm, khe LM2596 46.0 × 20.5 mm
  (theo X: mạch + 0.5 mm mỗi bên; theo Y: mạch + 0.25 mm mỗi bên — khe cũ
  đúng bằng kích thước mạch, 0.0 mm khe hở, không thể đặt mạch vào được),
  sâu 2.0 mm (= dày đệm VHB 2.0 mm, mạch đặt trên đệm sẽ ngang mặt khe),
  4 rãnh luồn dây rút 6.0 × 3.2 mm (không phải lỗ bắt vít — vị trí lỗ trên
  mạch buck thật chưa được xác minh; giữ buck bằng đệm mút VHB 2.0 mm + 1
  dây rút/mạch). **Dây rút không đi qua giữa mạch:** 4 rãnh nằm cách tâm
  mỗi mạch ±13.0 mm theo X và lệch 8.0 mm về phía khe giữa 2 mạch, để dây
  rút chạy ở làn trống bên cạnh cuộn cảm 12 × 12 mm ở giữa mạch, KHÔNG đè
  lên cuộn cảm (làn này cách cuộn cảm 0.75 mm và còn nằm trong mép mạch
  LM2596 0.75 mm — kiểm tra vị trí cuộn cảm thật trên mạch của bạn; nếu
  cuộn cảm thật rộng hơn 12 mm hoặc lệch tâm thì luồn dây rút vào làn
  trống bên cạnh nó).
- **Cổng kiểm tra (gate):** kích thước mạch 54×23 / 45×20 mm và cuộn cảm
  12×12 mm ở giữa mạch là số trên catalogue, CHƯA đo trên mạch thật của
  bạn (blind round 5 m2). Nếu mạch thật không vào vừa khe, hoặc cuộn cảm
  thật lệch tâm khiến dây rút không luồn được bên cạnh nó, thì đo mạch thật
  và báo số đo — đừng cố ép.
- **Lưu ý:** gờ 0.5 mm còn lại giữa 2 khe KHÔNG phải vách thật — trên tub
  thật 2 mạch nằm trên mặt phẳng, cách nhau 1.0 mm không khí, không có vách.
  Gờ này chỉ là phần đế còn lại giữa 2 khe trong miếng test (không thể làm
  khe rộng hơn 0.25 mm/bên theo Y vì 2 mạch đã gần nhau — chỉ nới được theo
  X, blind round 5 m2). Đừng test độ bền của gờ này.
- **Đo:** đặt 2 mạch buck thật (kèm đệm VHB 2.0 mm) vào 2 khe, luồn dây rút
  qua 2 rãnh của mỗi mạch.
- **Đạt:** cả 2 mạch đều vào vừa, dây rút luồn được qua rãnh và ôm qua mạch.
  Nếu mạch không vào thì đo lại khe và báo số đo.

### 3. Bu lông M3 / insert đồng — `fit_test_m3_insert` (26 × 12 × 11.0 mm)

- **Test cái gì:** lỗ bu lông M3 và lỗ ép insert đồng có đúng không — ở CẢ
  2 cỡ trụ thật.
- **Kích thước đúng:** lỗ xuyên Ø3.2 mm, lỗ ép insert Ø4.0 mm sâu 8.0 mm,
  khối 9.0 × 9.0 mm (trụ tầng dưới, tường 2.5 mm) VÀ khối 8.0 × 8.0 mm
  (trụ mái, tường 2.0 mm — chỗ chật nhất, miếng test cũ không test).
  Insert đồng M3: ngoài Ø4.2 mm, dài 5.0 mm. Bu lông: M3 × 45 (tầng dưới) /
  M3 × 40 (tầng trên).
- **Kích thước đúng (sửa):** đế 26 × 12 mm cho viền 1.5 mm quanh khối ở
  mọi phía (bản cũ 26 × 11 mm chỉ có viền 1.0 mm theo Y nên câu "≥1.5 mm
  mọi phía" là sai — đã sửa, blind round 5 m5).
- **Đo:** ép insert đồng thật vào từng lỗ Ø4.0 (cả khối 9×9 và khối 8×8)
  cho tới khi chạm đáy lỗ — mặt insert phải thấp hơn mặt khối **3.0 mm**
  (đo bằng thước kẹp). Insert ép ngang mặt khối là chưa đủ sâu. Rồi xỏ bu
  lông M3 qua.
- **Đạt:** insert ép vào chặt ở CẢ 2 khối, không lỏng, không nứt khối nhựa
  (đặc biệt khối 8×8 tường chỉ 2.0 mm); insert ngồi đúng sâu 3.0 mm dưới
  mặt khối; bu lông M3 xỏ qua được và vặn vào insert được.
- **Lưu ý:** miếng này in **lật ngược** so với chi tiết thật (lỗ insert
  hướng lên trên) để in được mà không cần support. Độ vừa thì giống hệt.

### 4. Công tắc KCD11 (tub v2) — `fit_test_kcd11` (60 × 18 × 3.0 mm)

- **Test cái gì:** công tắc KCD11 có vừa lỗ trên tub v2 không.
- **Kích thước đúng:** lỗ công tắc 13.75 × 9.0 mm (bo góc R0.4), thân
  công tắc 13.3 × 8.5 mm; mép cánh tub cách lỗ 3.5 mm; rãnh dây rút DC5521
  và rãnh dây rút hộp cầu chì ở 2 bên lỗ (đúng vị trí trên tub v2): rãnh
  hộp cầu chì ở vị trí tương đối −14.0 mm theo X so với tâm công tắc
  (cách mép lỗ 4.88 mm, đúng như trên tub — rãnh X = 51.0 so với tâm
  công tắc X = 65.0); cặp rãnh còn lại ở −24.0 mm cũng có trên miếng
  test 60 mm nên test cả 2 cặp ở đây.
- **Lưu ý:** miếng này KHÔNG có trụ lục giác — trên tub v2 công tắc ở
  (65.0, −66.5) và không có trụ NO.23 nào trong vòng 20 mm (trụ gần nhất
  cách 27.7 mm). Miếng test cũ test hình học của tấm NO.2 cũ (công tắc
  cách trụ 7.0 mm) và gọi đó là test v2 — sai, đã bỏ.
- **Đo:** đặt công tắc thật vào lỗ.
- **Đạt:** công tắc vào vừa, lẫy gài chặt. (Khe hở 0.5 mm tới trụ NO.23
  chỉ đúng với tấm NO.2 cũ, không áp dụng cho tub v2 — nhưng khi lắp tấm
  NO.2 cũ, trụ (35, −44) phải lắp mặt phẳng hướng về phía công tắc: mặt
  phẳng cách trục 2.35 mm cho khe hở 0.50 mm, còn góc hướng về công tắc
  (2.71 mm) sẽ chồng lấn −0.14 mm, công tắc không vào được.)

### 5. Lỗ chân LiDAR — `fit_test_lidar_legs` (80 × 68 × 3.0 mm)

- **Test cái gì:** 4 lỗ bắt chân của RPLIDAR A1M8-R5 có đúng khoảng cách
  không — CẢ 2 cặp VÀ khoảng cách giữa 2 cặp.
- **Kích thước đúng:** 4 lỗ Ø2.7 mm (lỗ bắt vít M2.5): cặp trước cách nhau
  **56.0 mm**, cặp sau cách nhau **40.0 mm**, và 2 cặp cách nhau **70.0 mm**
  (tâm cặp trước X = 86.0, tâm cặp sau X = 16.0). Miếng test cũ xoay 90°
  nên 2 cặp chỉ cách nhau 18.0 mm — khoảng cách 70.0 mm thật chưa bao giờ
  được test; miếng mới đặt 4 lỗ đúng vị trí tương đối thật (cặp trước
  (+35, ±28), cặp sau (−35, ±20)) nên test cả 3 số đo cùng lúc. Thành
  miếng 3.65 mm / 4.65 mm quanh lỗ.
- **Đo:** đặt 4 chân LiDAR (hoặc 4 vít M2.5) vào 4 lỗ, đo khoảng cách tâm
  cặp trước – cặp sau bằng thước kẹp (phải là 70.0 mm).
- **Đạt:** cả 4 chân/vít đều vào được cùng lúc, không phải ép.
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

### 7. Rãnh LM18200 — `fit_test_lmd` (64 × 40 × 3.0 mm)

- **Test cái gì:** 4 rãnh chéo bắt mạch LM18200 có đúng bước lỗ không.
- **Kích thước đúng:** 4 rãnh chéo 45° (6.8 × 3.3 mm) ở bước 52.5 × 28.5 mm
  — đúng như rãnh trên tub thật.
- **Đo:** đặt mạch LM18200 thật lên miếng, 4 lỗ bắt vít phải nằm trên 4 rãnh
  cùng lúc.
- **Đạt:** cả 4 lỗ đều khớp rãnh, không phải ép.

### 8. Bu lông stack ở chiều cao thật — `fit_test_stack` (26 × 12 × 47.0 mm)

- **Test cái gì:** bu lông M3 có vừa đúng ở chiều cao stack thật không (tầng
  dưới 44.0 mm, tầng trên 41.5 mm).
- **Kích thước đúng:** đế 26 × 12 × 3.0 mm, trụ 9×9 mm cao 44.0 mm (tầng
  dưới) và trụ 8×8 mm cao 41.5 mm (tầng trên); mỗi trụ có lỗ ép insert
  Ø4.0 mm sâu 8.0 mm ở đầu trên và lỗ xuyên Ø3.2 mm suốt thân.
- **Đo:** ép insert đồng vào từng lỗ cho tới khi chạm đáy (mặt insert thấp
  hơn mặt trụ 3.0 mm, như miếng số 3), rồi vặn bu lông thật từ TRÊN xuống
  — M3 × 45 vào trụ 44.0 mm, M3 × 40 vào trụ 41.5 mm. Đo đầu bu lông từ
  mặt DƯỚI đế bằng thước kẹp (chọc que đo qua lỗ Ø3.2): trụ dưới đầu bu
  lông cách mặt dưới đế **2.0 mm** (tức là thò 1.0 mm dưới đáy trụ — đúng
  như thò 1.0 mm dưới đáy tub thật); trụ trên đầu bu lông cách mặt dưới
  đế **4.5 mm** (không thò ra ngoài).
- **Đạt:** bu lông vặn chặt, đầu bu lông ngồi sát mặt trụ, và độ sâu đầu bu
  lông đúng 2.0 / 4.5 mm (±0.5 mm). Độ sâu đầu bu lông là số phân biệt:
  insert nằm ở đầu trên của miếng test (đã lật) nên bu lông nào cũng vặn
  được vào insert — chỉ độ sâu đầu mới tố bu lông sai chiều dài. Nếu đầu
  bu lông thò ra dưới đế hoặc sâu hơn số trên quá 0.5 mm thì bu lông sai
  — đừng thay chiều dài bu lông, dùng đúng M3 × 45 (dưới) / M3 × 40 (trên)
  theo docs/ASSEMBLY.md.
- **Lưu ý:** 2 trụ cao 44.0 / 41.5 mm, in không có brim — nếu trụ bị
  rung/lệch khi in thì bật brim trong Bambu Studio rồi in lại.

## Những gì bộ test KHÔNG kiểm tra được

- **Hộp cầu chì 10 A:** kích thước thật của hộp chưa đo được (mục M1 vòng 4)
  nên không có miếng test vừa hộp — miếng KCD11 đã test đúng vị trí 2 cặp
  rãnh dây rút của hộp. Đo hộp thật rồi báo số đo.
- **Khe hở nắp motor 0.25 mm:** bộ test không đo được khe 0.25 mm (mục M2
  vòng 4) — phải đo trực tiếp nắp motor thật bằng thước kẹp khi lắp tub.
- **Khoảng cách trụ trước – mép tub (minor m1 vòng 5):** 2.40 mm là số của
  bản vẽ, build kiểm tra bằng `Tub_front_pillar_to_outline` — đo lại trên
  tub đã in nếu nghi ngờ.
- **Khe hở 1.0 mm giữa 2 mạch buck (minor m2 vòng 5):** miếng buck test kích
  thước từng mạch, còn khe hở giữa 2 mạch chỉ kiểm tra được khi đặt cả 2
  mạch lên tub thật.
- **Lưới bánh răng, QSK3786 +5V/OUT, định mức DC của KCD11:** các mục bị
  chặn vì chưa có số đo — bộ test không thay thế được việc đo phần cứng thật.

## Gửi feedback lại như thế nào

Với mỗi miếng, gửi lại:

1. Đạt hay không đạt (theo tiêu chí trên).
2. Số đo thật bằng thước kẹp (ví dụ: khay STC đo được 39.8 mm thay vì 40.0 mm).
3. Ảnh chụp chỗ không vừa (nếu có).

Mình sẽ chỉnh lại CAD theo số đo thật của bạn rồi mới in bản chính.
