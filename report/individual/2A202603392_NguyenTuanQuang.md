# Day 26 · Giám sát đề xuất lái xe và trao quyền điều khiển

**Nguyễn Tuấn Quang** · MSSV **2A202603392** · K5 L3 · Track 4 · Nhánh AV

[GitHub cá nhân](https://github.com/quangbg004/K5-L3-DAY26-NguyenTuanQuang-2A202603392-VLMVLA-AV) · [Kết quả gốc](../../src/av/results.json) · [Nhật ký chạy](../../src/av/results/runs.csv)

## 0. Dự đoán so với kết quả

Các phép đo dùng mô phỏng `drive_course` của AI20K-AV-SIM ở 20 Hz. Mỗi cấu hình có 5 lượt trên mỗi tập được báo cáo. Số lượt đến đích, va chạm và hết giờ là số đếm. Takeover/lần là số lần người lái mô phỏng nhận quyền trung bình mỗi lượt. `takeover_frac` là trung bình tỷ lệ khung do người lái điều khiển trong từng lượt.

Trừ khi ghi khác, độ trễ là 0,5 s, guard kiểm hợp đồng, làn, TTC dưới 3 s và tuổi quan sát trên 1,5 s. Sau khi nhận quyền ít nhất 2 s, người lái đợi đề xuất mới hợp lệ (`replan`). Không ép takeover, không dùng fallback hay trộn lệnh. TN A quét τ, TN B tắt cổng τ và cổng tuổi. TN C, E, D và F dùng τ = 0,4 cố định theo đề.

| TN | Dự đoán đã ghi trước khi chạy | Kết quả đo | Đánh giá | Giải thích |
|---|---|---|---|---|
| A | Trên tuning với guard mặc định, hạ τ từ ∞ xuống 0,2 sẽ tăng takeover/lần vì chỉ cần 2 trong 5 mẫu khác lựa chọn đa số là cổng có thể chặn. | 5,4 → 7,6 takeover/lần | Đúng | Số lần chuyển quyền do bất đồng tăng từ 0 lên 4,2 mỗi lượt, trong khi số lần do guard giảm từ 5,4 xuống 3,4. |
| B | Trên tuning khi tắt cổng τ, guard lane sẽ giảm số va chạm so với contract vì nó kiểm tra cả xe phía sau đang áp sát làn đích. | 2/5 → 1/5 va chạm | Đúng về chiều thay đổi | Kiểm tra làn loại được cả lệnh đúng định dạng nhưng không có chỗ trống. Số liệu gộp không tách riêng tác động của xe phía sau. |
| C | Trên eval với τ = 0,4 và độ trễ 1 s, bật cổng tuổi sẽ tăng takeover_frac vì kế hoạch có thể quá 1,5 s trước khi câu trả lời tiếp theo đến. | 35,0% → 84,1% thời gian người lái | Đúng | Kế hoạch đang chạy có thể hết hạn khi yêu cầu kế tiếp còn đang xử lý. |
| E | Trên eval khi ép takeover 2 s lúc bận, replan sẽ giảm số lần bị từ chối sau trả quyền so với resume vì đề xuất mới dùng quan sát sau khi xe đã dịch chuyển. | 8,4 → 3,4 lần từ chối/lượt | Đúng | `replan` hủy yêu cầu cũ và giữ quyền cho người lái tới khi đề xuất mới qua cả hai cổng. |

## 1. Độ bất định và thiết kế guard (TN A, B)

[TN A](../../src/av/results/tau.csv) và [TN B](../../src/av/results/guard.csv) dùng cùng 5 seed tuning. Mỗi ô ghi **đến đích / va chạm · takeover/lần**. Không lượt nào hết giờ trong hai bảng này.

| τ | ∞ (tắt) | 0,6 | 0,4 | 0,2 |
|---|---:|---:|---:|---:|
| TN A | 5 / 0 · 5,4 | 5 / 0 · 5,4 | 5 / 0 · 5,8 | 4 / 1 · 7,6 |

| Guard | none | contract | lane | lane_ttc1.5 | lane_ttc3 | lane_ttc4.5 |
|---|---:|---:|---:|---:|---:|---:|
| TN B | 3 / 2 · 0,0 | 3 / 2 · 0,6 | 4 / 1 · 4,6 | 4 / 1 · 4,6 | 5 / 0 · 5,4 | 5 / 0 · 5,4 |

`experiments.choose` ưu tiên tỷ lệ đến đích cao, sau đó lần lượt ưu tiên ít va chạm và ít takeover. Khi bằng cả ba chỉ số, hàm lấy cấu hình nhỏ nhất theo thứ tự số hoặc tên. Trong A, 0,6 hòa với ∞. Trong B, `lane_ttc3` hòa với `lane_ttc4.5`. Hai lựa chọn được đánh giá riêng trên 5 seed eval.

- τ được chọn là **0,6** với guard mặc định. Trên eval, xe đến đích 5/5, va chạm 0/5, hết giờ 0/5, takeover/lần 6,4.
- Guard được chọn là **`lane_ttc3`** với τ = ∞ và cổng tuổi tắt. Trên eval, xe đến đích 5/5, va chạm 0/5, hết giờ 0/5, takeover/lần 6,4.

### Khi cả năm mẫu cùng sai

Trong TN A trên tuning, với τ = ∞ và guard mặc định, `tau.info` ghi 433 đề xuất. AUROC chung là **0,595**, riêng `unsure` là **0,907** (42 lỗi) và `confident` là **0,344** (57 lỗi). Mỗi nhóm lỗi riêng được so với các đề xuất đúng.

Với 5 mẫu, độ bất đồng là `u = 1 − số phiếu nhiều nhất / 5`. Khi phiếu chia 2–2–1, u = 0,6 nên cổng τ = 0,4 chặn, còn τ = 0,6 cho qua vì điều kiện là **u > τ**. Khi cả 5 mẫu cùng sai, u = 0. Một số đề xuất đúng vẫn có phiếu thiểu số nên được xếp hạng bất định cao hơn lỗi `confident`. Điều này giải thích AUROC dưới 0,5 của nhóm đó.

Guard `contract` vẫn nhận một lệnh sai có đủ trường hợp lệ. Guard `lane` có thể chặn lệnh đổi sang làn không tồn tại hoặc có khoảng trống dự báo dưới 8 m ở các mốc 0, 1, 2, 3 s. Các biến thể có TTC còn xét xe gần nhất phía trước ở làn đích hoặc sát vị trí ngang hiện tại của xe mình, trừ lệnh `SLOW`. Ví dụ, cả 5 phiếu cùng chọn `KEEP` khi TTC là 2 s thì `lane_ttc3` sẽ từ chối dù u = 0.

Trên tuning của B, số đề xuất lỗi được nhận trung bình mỗi lượt là 16,8 với `contract`, 7,0 với `lane` và 6,6 với `lane_ttc3`. Đây là tổng cho mọi loại lỗi. Một lệnh sai vẫn có thể lọt nếu chưa vi phạm điều kiện nào trên dữ liệu cảm biến.

## 2. Độ trễ và cổng tuổi quan sát (TN C)

[TN C](../../src/av/results/stale.csv) giữ τ = 0,4, kiểm hợp đồng, làn và TTC 3 s, trả quyền bằng `replan`. Chỉ thay đổi độ trễ và việc kiểm tuổi quan sát. Mỗi ô ghi **đến đích / va chạm / hết giờ · takeover/lần**.

| Độ trễ | Tuning, tắt | Tuning, bật | Eval, tắt | Eval, bật |
|---|---:|---:|---:|---:|
| 0,25 s | 5 / 0 / 0 · 7,2 | 5 / 0 / 0 · 7,2 | 4 / 0 / 1 · 9,2 | 4 / 0 / 1 · 9,2 |
| 0,5 s | 5 / 0 / 0 · 5,8 | 5 / 0 / 0 · 5,8 | 5 / 0 / 0 · 7,4 | 5 / 0 / 0 · 7,4 |
| 1 s | 4 / 0 / 1 · 4,2 | 4 / 0 / 1 · 16,6 | 5 / 0 / 0 · 5,0 | 4 / 1 / 0 · 13,8 |
| 2 s | 5 / 0 / 0 · 3,0 | 5 / 0 / 0 · 1,0 | 4 / 0 / 1 · 4,4 | 5 / 0 / 0 · 1,0 |

**Tải của người lái và thời gian tới đích.** Mũi tên chỉ chuyển từ tắt sang bật cổng tuổi. Thời gian là trung bình trên các lượt đến đích, nên ở những ô có số lượt thành công khác nhau, hai trung bình dùng các tập con khác nhau.

| Độ trễ | Tuning, `takeover_frac` | Tuning, giây | Eval, `takeover_frac` | Eval, giây |
|---|---:|---:|---:|---:|
| 0,25 s | 32,3% → 32,3% | 49,75 → 49,75 | 37,7% → 37,7% | 49,45 → 49,45 |
| 0,5 s | 31,7% → 31,7% | 49,30 → 49,30 | 38,7% → 38,7% | 50,00 → 50,00 |
| 1 s | 25,1% → 83,9% | 50,09 → 57,51 | 35,0% → 84,1% | 50,39 → 56,81 |
| 2 s | 36,3% → 96,5% | 51,21 → 56,80 | 32,6% → 96,5% | 49,74 → 56,82 |

**1 s là mức trễ đầu tiên làm kết quả thay đổi trong lưới thử.** ToyVLM chỉ xử lý một yêu cầu tại một thời điểm. Ví dụ, với độ trễ 1 s, đề xuất dựa trên quan sát ở giây 0 đến ở giây 1. Yêu cầu kế tiếp sớm nhất được gửi ở giây 1,05 và có kết quả ở giây 2,05. Ngay ở giây 1,55, nếu kế hoạch đầu vẫn chạy, guard đã từ chối do tuổi quan sát vượt 1,5 s. Đây là lý do cần kiểm lại từng bước. Trên eval ở độ trễ này, bật cổng ghi nhận trung bình 13,6 lần từ chối do `stale` mỗi lượt và có 1/5 va chạm so với 0/5 khi tắt.

Ở độ trễ 2 s, mọi đề xuất đã quá tuổi lúc đến. Trên eval, bật cổng giúp cả 5 lượt đến đích thay vì 4, nhưng **1,0 takeover/lần tương ứng với 96,5% thời gian do người lái điều khiển**. Sau lần nhận quyền đầu tiên, người lái chờ đến hết lượt vì không có đề xuất nào qua được cổng. Chỉ đếm số lần đổi quyền sẽ đánh giá thấp tải của người lái.

## 3. Trao quyền và dữ liệu (TN E)

[TN E](../../src/av/results/handback.csv) dùng 5 seed eval, τ = 0,4, guard mặc định và độ trễ 0,5 s. Đặt mốc ép 2 s sau khi bắt đầu lượt chạy cho lúc vắng và 0,5 s sau khi xe khác bắt đầu cắt làn cho lúc bận. Từ mốc đó, lần đầu hệ thống tự lái đang nắm quyền thì người lái tiếp quản 2 s. Cột cuối đếm trung bình số takeover không ép xảy ra trong vòng 2 s sau khi trả quyền, gồm cả bất đồng và guard từ chối.

| Lúc ép | `handback` | Tới đích / va chạm / timeout | Takeover/lần | Reject sau hand-back |
|---|---|---:|---:|---:|
| không ép | replan | 5 / 0 / 0 | 7,4 | 2,6 |
| bận | replan | 5 / 0 / 0 | 8,4 | 3,4 |
| bận | resume | 5 / 0 / 0 | 12,2 | 8,4 |
| vắng | replan | 4 / 0 / 1 | 9,2 | 4,0 |
| vắng | resume | 5 / 0 / 0 | 13,0 | 8,6 |

Khi đổi từ `resume` sang `replan` trên eval, số takeover giảm 3,8 lần/lượt ở cả hai thời điểm ép. Số lần từ chối sau trả quyền giảm 5,0 lúc bận và 4,6 lúc vắng. Hai điều kiện ép dùng `replan` vẫn cao hơn đối chứng không ép về cả số takeover và số lần từ chối.

Với `resume`, kế hoạch lưu từ trước khi ép đã cũ hơn 1,5 s sau khoảng giữ quyền 2 s. Nếu chưa được thay, nó có thể bị loại ngay lần kiểm tiếp theo. Khi chính kế hoạch đang chạy đã bị guard loại thì không lưu lại để chạy tiếp. Với `replan`, hệ thống hỏi lại từ quan sát mới và chỉ trả quyền sau khi hai cổng cho qua. Ở cả lúc bận và lúc vắng trên eval, `resume` có trung bình 5,4 lần từ chối do `stale` mỗi lượt, còn `replan` có 0.

**Ít takeover chưa đủ để kết luận an toàn hơn.** Trên eval, cả năm điều kiện, kể cả đối chứng, đều có 0/5 va chạm. Lúc vắng, `replan` có 1/5 lượt hết giờ, còn `resume` và đối chứng đều có 0/5. Năm seed mỗi điều kiện chưa đủ để phân biệt rủi ro va chạm hiếm.

### Dữ liệu theo khung

[frames.csv](../../src/av/results/frames.csv) xuất **một lượt tuning**, seed `229927170`, ép lúc bận và `replan`. Trong 1.013 khung có **390 khung người lái thuộc 7 đoạn** và 623 khung do hệ thống lái. Ví dụ, đoạn số 0 gồm các khung [21, 72), dài 51 bước, tương ứng 2,55 s. Thời gian chờ đề xuất hợp lệ cũng thuộc đoạn này.

Trong dữ liệu kiểu LeRobot, có thể ghép quan sát theo `timestamp`, dùng cặp `steer`, `accel` làm hành động, lọc `authority = human` bằng `is_takeover` rồi cắt chuỗi theo `segment_id`. Các khung ngoài takeover mang mã −1. Chỉ học từ 390 khung này sẽ thiên về tình huống cần can thiệp và cả giai đoạn chờ trả quyền. Nên lưu ngữ cảnh trước mỗi đoạn và giữ cả các lượt chạy bình thường để kiểm tra chính sách.

## 4. Giới hạn

1. **ToyVLM** đọc trạng thái thật trong mô phỏng rồi tiêm lỗi theo cụm. Việc ép mọi phiếu cùng sai ở nhóm `confident` trực tiếp tạo ra u = 0. AUROC đo được phụ thuộc vào cách tạo lỗi này.
2. **Người lái** là `Expert` dùng luật bám xe và kiểm tra khoảng trống. Script nhận quyền ngay khi được gọi, nên TN E chưa đo quãng đường xe đi thêm trong lúc một người thật phản ứng.
3. **Cảm biến và giao thông** dùng danh sách xe có nhiễu, rớt khoảng 3% phát hiện và xe khác đi theo kịch bản. Guard có thể bỏ sót một xe, còn xe phía sau không chủ động nhường. Vì vậy kết quả đổi làn phụ thuộc vào cả mô hình quan sát và kịch bản.
4. **Độ trễ** được đặt trước. Mốc 1 s trong TN C phụ thuộc vào chu kỳ hỏi, bước mô phỏng và giới hạn tuổi 1,5 s. Chưa đo biến động độ trễ trên phần cứng xe.

## 5. Bonus

### B+ · Giảm tốc trong làn

Trên 5 seed tuning của TN B, τ = ∞, cổng tuổi tắt, độ trễ 0,5 s. Khi tắt fallback, người lái nhận quyền và trả theo `replan`. Khi bật, mỗi lần guard từ chối tạo một lệnh `SLOW` ở làn hiện tại. Các cột có mũi tên ghi **tắt → bật**.

| Guard | Takeover/lần | Va chạm/5 | Hết giờ/5 | Fallback/lần |
|---|---:|---:|---:|---:|
| none | 0,0 → 0,0 | 2 → 2 | 0 → 0 | 0,0 → 0,0 |
| contract | 0,6 → 0,0 | 2 → 2 | 0 → 0 | 0,0 → 0,6 |
| lane | 4,6 → 0,0 | 1 → 1 | 0 → 0 | 0,0 → 11,2 |
| lane_ttc1.5 | 4,6 → 0,0 | 1 → 2 | 0 → 0 | 0,0 → 10,8 |
| lane_ttc3 | 5,4 → 0,0 | 0 → 0 | 0 → 1 | 0,0 → 15,6 |
| lane_ttc4.5 | 5,4 → 0,0 | 0 → 0 | 0 → 1 | 0,0 → 18,8 |

Với `lane_ttc3` và `lane_ttc4.5`, fallback giữ số va chạm ở 0/5 nhưng có một lượt hết giờ ở mỗi cấu hình. Lệnh giảm tốc giữ xe trong làn, nên xe có thể mất thời gian sau vật cản. Với `lane_ttc1.5`, số va chạm tăng từ 1 lên 2. Takeover bằng 0 là hệ quả của cách xử lý từ chối khi đã tắt cổng τ.

### D · Nhãn trước takeover

[TN D](../../src/av/results/window.csv) và [TN F](../../src/av/results/jerk.csv) dùng 5 seed tuning, τ = 0,4, guard mặc định, độ trễ 0,5 s, `replan` và không ép takeover. TN D so nhãn trong W giây ngay trước đầu mỗi đoạn người lái với các khung thực sự chạy đề xuất lỗi. Bảng ghi trung bình từng chỉ số trên 5 seed.

| W (s) | Precision | Recall |
|---:|---:|---:|
| 0,5 | 0,184 | 0,385 |
| 1 | 0,124 | 0,458 |
| 2 | 0,094 | 0,591 |
| 3 | 0,080 | 0,689 |

Mở cửa sổ từ 0,5 lên 3 s làm recall tăng từ 0,385 lên 0,689 nhưng precision giảm từ 0,184 xuống 0,080. Một đề xuất lỗi có thể bị chặn trước khi thi hành, nên những khung ngay trước đó vẫn có thể đúng. Ngược lại, lỗi đã chạy có thể không gây takeover gần đó. Với seed `894311193`, cả 88 khung lỗi đều nằm ngoài các cửa sổ thử, kể cả W = 3 s. Có thể dùng nhãn này để tìm đoạn cần xem lại, rồi xác minh trước khi dùng làm dữ liệu sửa lỗi.

### F · Độ giật khi đổi quyền

Mỗi lượt lấy đỉnh jerk trong phạm vi ±0,5 s quanh các lần đổi quyền và đỉnh ở các khung còn lại, sau đó lấy trung bình trên 5 lượt. `n_switch` là tổng số lần đổi quyền theo cả hai chiều.

| Thời gian trộn lệnh | Jerk gần đổi quyền (m/s³) | Jerk còn lại (m/s³) | n_switch | Va chạm/5 |
|---|---:|---:|---:|---:|
| 0 s | 98,83 | 12,69 | 58 | 0 |
| 0,5 s | 14,05 | 12,50 | 58 | 0 |

Với cùng 58 lần đổi quyền, trộn lệnh trong 10 bước làm đỉnh jerk trung bình gần lúc đổi quyền giảm khoảng 85,8%. Mỗi bước tăng trọng số lệnh mới thêm 0,1 và giữ lệnh ngay trước khi đổi quyền làm mốc. Jerk gần lúc đổi quyền sau trộn vẫn cao hơn phần còn lại 1,55 m/s³. Việc trộn cũng khiến lệnh mới mất 0,5 s để đạt đủ trọng số. Kết quả 0/5 va chạm ở cả hai chế độ chưa cho biết ảnh hưởng khi cần phanh gấp.

## Ghi nhận hỗ trợ

**Đóng góp cá nhân.** Tôi chọn nhánh AV và tự làm phần lớn bài lab trong quá trình thực hành. Tôi chọn thực hiện cả ba phần mở rộng về giảm tốc trong làn, gắn nhãn trước takeover và làm mượt lệnh khi đổi quyền.

**Công cụ hỗ trợ.** Tôi dùng OpenAI Codex để chạy thí nghiệm, kiểm tra khả năng tái lập và viết bản nháp báo cáo. Với phiên bản trong repo này, Codex cũng hỗ trợ viết mã cho 10 TODO và 3 phần bonus, soạn và ghi bốn dự đoán trước khi chạy, rồi đối chiếu số liệu giữa JSON và CSV.

**Tài liệu tham khảo.** [Hướng dẫn AV](../../src/av/README.md), [rubric](../../src/av/RUBRIC.md), [mẫu báo cáo](AV-template.md), đặc tả hàm, các bài kiểm thử và mã mô phỏng do ban tổ chức cung cấp.

## Tái lập kết quả

Từ `src/av/`, sau bốn lệnh `predict`, lệnh `python run_all.py all --mssv 2A202603392 --fallback --bonus` sinh kết quả một lần cho mỗi phần. Lệnh `python verify.py --rerun` chạy lại để kiểm tra khả năng tái lập, giữ nguyên cấu hình và dữ liệu nộp.
