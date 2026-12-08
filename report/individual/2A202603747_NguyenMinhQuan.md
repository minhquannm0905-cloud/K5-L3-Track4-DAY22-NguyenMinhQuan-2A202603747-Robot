# Báo cáo Day 22 · Nhánh Robot · Nhận thức 3D

Họ tên: Nguyễn Minh Quân · MSSV: 2A202603747 · Lớp: K5 L3 · Ngày: 08/12/2026

Số liệu lấy từ `src/robot/results.json`, bốn CSV trong `src/robot/results/` và `results/ground_choice.json`, được sinh bằng mã của bài. Chọn tham số LiDAR và stereo trên seed 0–4; đánh giá cuối trên seed 5–9. Thí nghiệm depth minh họa dùng seed 0; sparse dùng seed 0–4; TUM dùng 8 ảnh đi kèm. Các tỉ lệ trong bảng thuộc thang 0–1 trừ cột ghi rõ phần trăm.

## 1. Depth và median scaling

| predictor `noisy` | AbsRel | RMSE (m) | δ1 | scale |
|---|---|---|---|---|
| none | 0.2000 | 1.1213 | 0.4993 | 1.0000 |
| median | 0.0406 | 0.2805 | 1.0000 | 1.2586 |

Sau least-squares, `xyz_median_m = 0.1439`, `xyz_p95_m = 0.6680`: khoảng 95% điểm được chấm có sai số 3D không quá 0.6680 m. Đây là phân vị trên ảnh đo, không phải giới hạn sai số cho mọi điểm hay bảo đảm cho cảnh mới. 5% điểm còn lại có thể sai lớn hơn. Phép backproject rồi project có sai số lớn nhất 0.0000 m trên 66040 pixel hợp lệ.

Predictor noisy có sai lệch thang đo khoảng ×0.8. Median scaling dùng `median(gt)/median(pred)` để khử sai lệch tỉ lệ, cho phép đánh giá hình dạng depth tương đối. Nó giảm AbsRel từ 20.00% xuống 4.06%, nhưng sử dụng GT của ảnh đang chấm; robot thực tế không có GT dày để tính hệ số này. Muốn có khoảng cách theo mét lúc vận hành cần hiệu chuẩn độc lập hoặc cảm biến đo khoảng cách. Số XYZ ở trên thuộc bước LSQ, không phải hàng median.

## 2. Mô hình tương đối và điểm thưa

| predictor `relative` | AbsRel | δ1 |
|---|---|---|
| none | 0.7430 | 0.0000 |
| median | 0.1173 | 0.9257 |
| lsq_depth | 0.0810 | 0.9202 |
| lsq_disparity | 0.0397 | 1.0000 |

Đầu ra relative có dạng `a/z + b`. Trong không gian disparity, fit `s*pred+t ≈ 1/gt` khử được cả scale và shift, sau đó đảo về depth. Đảo trực tiếp thành `1/(a/z+b)` tạo quan hệ phi tuyến theo z; nhân median chỉ sửa một hệ số và LSQ trên depth cũng không mô tả đúng quan hệ này. Mô hình metric đã trả mét nên đánh giá thô không căn chỉnh là cần thiết; nếu có lệch hệ thống, hiệu chuẩn scale/shift trong không gian depth bằng tập hiệu chuẩn hoặc điểm đo độc lập, rồi cố định/quản lý hiệu chuẩn khi vận hành.

**2b.** Trung bình trên seed 0–4, predictor `relative`:

| căn bằng | % pixel toàn ảnh | AbsRel | xyz_p95 (m) |
|---|---|---|---|
| gt_dense | 85.9896 | 0.0398 | 0.6693 |
| sparse, mỗi 6 hàng | 7.0807 | 0.0398 | 0.6702 |
| sparse, mỗi 12 hàng | 3.4674 | 0.0398 | 0.6725 |
| sparse, mỗi 24 hàng | 1.6940 | 0.0399 | 0.6734 |

Đây là mật độ thực đo từ `anchor_fraction`, khác các con số xấp xỉ trong đề do pixel không trúng cảnh bị loại. Trong phạm vi thí nghiệm, mật độ thấp nhất đã thử là 1.6940% chấp nhận được cho việc căn thang đo: AbsRel tăng khoảng 0.0002 và p95 tăng 0.0041 m so với dense. Tiêu chí ở đây là mức suy giảm so với dense dưới 0.001 AbsRel và 0.01 m p95; không có nghĩa sai số tuyệt đối khoảng 0.67 m đủ tốt để tránh va chạm.

Chỉ cần ước lượng hai hệ số và điểm tổng hợp phân bố đều nên giảm số anchor ít ảnh hưởng. LiDAR thật có che khuất, lệch ngoại tham số, lệch thời gian, nhiễu và điểm tập trung trên vài bề mặt; predictor thật cũng có sai lệch không tuân theo một phép affine toàn ảnh. Vì vậy chưa thể coi 1.6940% là mật độ tối thiểu chung cho robot thật.

## 3. Ngưỡng mặt đường

Trung bình seed tuning 0–4 từ bảng sweep; giữ `eps=0.4`. Ba chỉ số tách mặt đường không phụ thuộc eps.

Lưu ý định nghĩa trong mã runner: `object_points_lost` lấy trung bình trên toàn bộ điểm không phải GROUND (`~is_ground`), gồm cả tường/cột/vật thấp, không chỉ ô tô và người như phần mô tả README. Báo cáo giữ nguyên số do runner sinh; `low_obstacle_points_lost` đo riêng nhãn LOW.

| threshold (m) | ground_recall | object_points_lost | low_obstacle_points_lost |
|---|---|---|---|
| 0.1 | 0.9665 | 0.0270 | 0.2286 |
| 0.15 | 0.9883 | 0.0505 | 0.4390 |
| 0.2 | 0.9957 | 0.0759 | 0.5866 |
| 0.3 | 0.9999 | 0.1291 | 0.9798 |

Threshold mở rộng dải inlier quanh mặt phẳng, giữ được nhiều điểm đường cong/nhiễu nhưng đồng thời xóa điểm ở chân vật và vật thấp. Tăng từ 0.1 lên 0.3 m chỉ tăng ground recall khoảng 3.34 điểm phần trăm, trong khi mất điểm vật thấp tăng từ 22.86% lên 97.98%.

Chọn 0.1 m trong lưới cho robot ưu tiên tránh vật thấp vì có mức mất điểm thấp nhất. Đây là lựa chọn baseline tương đối, chưa đủ để khẳng định an toàn: ngay trên tuning vẫn mất gần 23% điểm vật thấp. Nên giữ một nhánh kiểm tra chướng ngại từ điểm gốc hoặc mô hình mặt đất cục bộ, thay vì dùng riêng box sau khi xóa mặt đất.

## 4. DBSCAN và box

Cấu hình mặc định trên seed 5–9 tạo 38.2 box/khung so với 9.2 box nhãn; tổng TP=37, FP=154, FN=9. Cấu hình đề xuất tạo 35.2 box/khung, vẫn nhiều hơn nhãn. Chỉ ô tô và người có nhãn, trong khi cột, tường và vật thấp cũng tạo cụm; các box ấy bị tính FP. Điểm đường còn sót và một vật bị tách thành nhiều cụm cũng tăng số box.

DBSCAN nối các vùng đủ mật độ thông qua chuỗi điểm lõi. Eps lớn có thể gộp hai vật gần nhau qua cầu điểm; eps nhỏ hoặc vật xa có điểm thưa có thể tách một vật, thậm chí đánh dấu phần lớn điểm là noise khi không đủ 5 láng giềng. Số box không nhất thiết giảm đơn điệu theo eps: ở threshold 0.1 trên tuning, eps 0.4/0.6/0.8 cho 34.0/82.2/64.6 box mỗi khung, vì tăng eps còn làm các nhóm trước đó là noise trở thành cụm.

Khi khoảng cách tăng, khoảng cách giữa các tia LiDAR trên bề mặt tăng; có thể tăng eps theo khoảng cách với giới hạn trên, đồng thời kiểm tra nguy cơ gộp vật. Box của bài thẳng trục với yaw=0 nên bao ô tô xoay hoặc hình chữ L quan sát được kém chính xác; mean IoU mặc định chỉ 0.4851 dù ghép ở ngưỡng IoU 0.3. Box xoay và phân loại cụm là hướng cải thiện.

## 5. Stereo và ảnh thật

Chọn theo quy tắc có sẵn: p95 XYZ nhỏ nhất trên tuning với coverage ≥ 0.8. Cấu hình 48 disparity, block 7 đạt tuning coverage 0.8377, AbsRel 0.0444, p95 0.6822 m. Cấu hình 32/5 có AbsRel thấp hơn (0.0423) nhưng p95 cao hơn (0.7031 m), nên tiêu chí ưu tiên đuôi sai số chọn 48/7.

| SGBM | numDisparities | blockSize | độ phủ | AbsRel | xyz_p95 (m) |
|---|---|---|---|---|---|
| seed 5–9, có kết cấu | 48 | 7 | 0.8394 | 0.0419 | 0.6437 |
| seed 5–9, không kết cấu | 48 | 7 | 0.6964 | 0.3533 | 4.9854 |

Depth stereo bằng `f*B/d`, với B=0.12 m và f=207.8461 pixel. Vùng màu phẳng không cung cấp đặc trưng để phân biệt các dịch chuyển trên cùng hàng; SGBM dễ ghép sai hoặc loại điểm. Phạt độ trơn không khôi phục được thông tin thiếu. Disparity nhỏ ở vật xa còn làm sai số depth nhạy với sai số ghép. Vì metric chỉ chấm các dự đoán hợp lệ, phải đọc kèm coverage để tránh kết luận tốt từ số ít điểm còn lại.

TUM RGB-D freiburg1_xyz: 8 ảnh, 320×240; chỉ chấm pixel GT hợp lệ không được đưa vào làm anchor. Các ô dưới là RMSE / XYZ p95, đơn vị mét, trung bình qua ảnh.

| TUM | 1 % | 5 % | 10 % |
|---|---|---|---|
| nearest | 0.1455 / 0.1416 | 0.0917 / 0.0537 | 0.0718 / 0.0329 |
| linear | 0.1268 / 0.2621 | 0.0811 / 0.1179 | 0.0639 / 0.0718 |

Linear làm mượt tốt trên bề mặt liên tục, giảm RMSE, nhưng nối qua biên tiền cảnh–hậu cảnh tạo nhiều điểm ở độ sâu trung gian không có thật. Nearest giữ bước nhảy độ sâu tốt hơn ở nhiều pixel nhưng có thể chép nhầm toàn bộ depth từ bên kia biên vào một số pixel, tạo lỗi rất lớn làm tăng RMSE. RMSE bình phương toàn bộ lỗi còn p95 đo phân vị và XYZ tính thêm độ dài tia, nên thứ hạng ngược nhau không mâu thuẫn.

Cho tránh va chạm, ưu tiên p95 XYZ cùng coverage, kiểm tra biên và vùng mất depth; theo các số này nearest phù hợp hơn. Tuy nhiên p95 bỏ qua đuôi 5%, nên vẫn cần xem lỗi cực trị/vật gần và giữ khoảng dự phòng, không dựa riêng vào một metric trung bình.

## 6. Đề xuất và rủi ro

| Thiết lập | threshold | eps | P | R | F1 | low lost |
|---|---|---|---|---|---|---|
| mặc định, seed 5–9 | 0.15 | 0.6 | 0.1937 | 0.8043 | 0.3122 | 0.4547 |
| chọn trên seed 0–4, báo trên seed 5–9 | 0.1 | 0.4 | 0.1648 | 0.6304 | 0.2613 | 0.2734 |
| F1 cao nhất trên tuning, báo seed 5–9 | 0.3 | 0.8 | 0.4933 | 0.8043 | 0.6116 | 0.9237 |

Tiêu chí chọn: ưu tiên threshold có `low_obstacle_points_lost` thấp nhất trên tuning, rồi chọn eps có F1 cao nhất trong threshold đó. Threshold 0.1 mất 0.2286 điểm vật thấp; eps 0.4 đạt F1 tuning 0.2308, hơn eps 0.6 (0.1203) và 0.8 (0.1385). Cặp F1 tốt nhất toàn lưới 0.3/0.8 đạt F1 tuning 0.5045 nhưng mất 0.9798 điểm vật thấp, không phù hợp ưu tiên này. Không dùng kết quả seed 5–9 để đổi quyết định.

Cấu hình tự chọn được lưu trong `src/robot/results/ground_choice.json`. Trên held-out: TP=29, FP=147, FN=17; mean IoU=0.4995, ground recall=0.9685, object points lost=0.0412. P và R được tính từ tổng TP/FP/FN của 5 khung; chỉ số mất điểm là trung bình từng khung theo runner. So với mặc định, low lost giảm từ 0.4547 xuống 0.2734 nhưng recall box giảm từ 0.8043 xuống 0.6304. Giữ điểm vật thấp không đồng nghĩa phát hiện được mọi vật thấp; bộ nhãn box không chấm nhóm này.

Rủi ro khi chuyển sang dữ liệu thật là đường dốc, gờ và mặt đường không phẳng khiến một mặt phẳng RANSAC toàn cảnh xóa nhầm chướng ngại hoặc giữ nhiều mặt đường. Mật độ/che khuất khác mô phỏng làm eps cố định thiếu ổn định. Cần kiểm thử trên dữ liệu được phép dùng, chia tập hiệu chuẩn và đánh giá độc lập, đo riêng vật thấp và bổ sung kiểm tra không gian bị chiếm từ điểm gốc trước khi điều khiển robot. Bài này chưa chạy KITTI/VinFast và chưa chứng minh độ an toàn triển khai.

## Bonus (nếu làm)

Không thực hiện bonus; hoàn thành phạm vi bắt buộc của nhánh Robot.

## Tái lập

Môi trường thực nghiệm: Windows, Python 3.12.10, NumPy 2.5.5, SciPy 1.18.1, MuJoCo 3.3.7, OpenCV headless 5.1.0.95. MuJoCo 4.1.0 gặp lỗi Windows Application Control khi nạp DLL; dùng 3.3.7 vẫn đáp ứng requirements của lab.

Chạy từ `src/robot` bằng `.venv/Scripts/python.exe`:

```powershell
.venv/Scripts/python.exe -X utf8 -m pytest -q
.venv/Scripts/python.exe -X utf8 run_all.py all
.venv/Scripts/python.exe -X utf8 run_all.py ground --seeds 5 6 7 8 9 --threshold 0.1 --eps 0.4 --out results/ground_choice.json
.venv/Scripts/python.exe -X utf8 verify.py --rerun
```

## Dùng AI

Đã dùng Codex để đọc yêu cầu, viết phần triển khai 9 TODO, xử lý môi trường, chạy kiểm thử/thí nghiệm và soạn báo cáo dựa trên kết quả sinh ra. Không sửa test, checker, seed hoặc lưới quét, không sửa tay file kết quả. Báo cáo có hỗ trợ AI; học viên cần tự rà soát, hiểu và giải thích được mã cùng các kết luận trước khi nộp theo quy định lớp.
