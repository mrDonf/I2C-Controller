# Nhận định: viết RTL thế nào để thiết kế tiêu thụ ít công suất

Tài liệu này rút kinh nghiệm từ ba bản RTL của cùng IP `apb_i2c`. Cả ba được PD bằng **cùng một flow** (Yosys + OpenROAD, sky130hd, 50 MHz và 100 MHz) và đo bằng **cùng testbench**:

| Bản | Thư mục | Đặc điểm |
|---|---|---|
| Normal | `Normal_I2C/` | RTL chức năng, không có ý thức về công suất |
| cg_rtl | `cg_rtl/rtl/` | Viết lại Normal theo quy tắc của tài liệu này, **không có cell ICG nào**; mọi ICG do tool chèn |
| LP | `LP_I2C/rtl/` | ICG đặt tay trong RTL (`lp_icg`, gate hai tầng), isolation, PMU, tùy chọn power gating |

Kết quả đo chi tiết nằm trong `power_study/README.md`. Các con số trích dưới đây:
- tính ở TT 25 °C, 1,8 V;
- "tb_power": testbench 25 kịch bản ngắn;
- "tb_real": mission profile 29 ms gồm sensor hub, target SMBus, EEPROM dùng DMA, standby.

## 1. Kết luận chính

1. **Ở IP điều khiển (control-dominated) như I2C, công suất động gần như chỉ đến từ clock.** Bản Normal ở pha nghỉ tốn 1675 µW:

   | Thành phần | µW |
   |---|---:|
   | Cây clock (CTS) | 960 |
   | ICG | 181 |
   | Chân clock của flop | 523 |
   | **Logic dữ liệu** | **12** |

   Tối ưu logic tổ hợp gần như vô nghĩa nếu cây clock vẫn chạy. **Mục tiêu số 1 của RTL là giảm số điểm nhận clock ở mọi chu kỳ**, gồm:
   - flop không được gate;
   - chân CLK của các ICG;
   - buffer clock nằm phía trước các ICG.
2. **Cách viết RTL quan trọng hơn option của tool.** Cùng một cấu hình synthesis và PD, chỉ viết lại RTL, công suất giảm **3,7–4 lần**:

   | Testbench | Normal | cg_rtl |
   |---|---:|---:|
   | tb_power | 1732 µW | 467 µW |
   | tb_real | 1267 µW | 312 µW |

   Các option clock gating và tối ưu công suất của tool (mục 5) chỉ dịch chuyển kết quả trong phạm vi nhỏ hơn nhiều.
3. **Tool chỉ gate được cái RTL cho nó thấy.** Clock gating khi synthesis chuyển "flop có enable" thành "ICG + flop", nhưng:
   - không tự tạo được enable khi RTL gán thanh ghi ở mọi chu kỳ;
   - không biết khi nào cả một khối nghỉ.
4. **Ít ICG lớn tốt hơn nhiều ICG nhỏ.** Mỗi ICG ở lá có chân CLK nhận clock ở mọi chu kỳ. Gate chi tiết hơn mức cần thiết làm *tăng* công suất. Ví dụ: `cg_rtl` row1 gate FIFO theo từng hàng nên dùng 90 ICG, và tốn hơn row0 (30 ICG) khoảng 40 %.
5. **Dừng clock ở mức SoC (Q-Channel) là đòn bẩy lớn nhất trong sử dụng thực tế**, độc lập với chất lượng RTL. Ở use case sensor hub, cho phép SoC dừng PCLK giữa hai lần đọc:

   | Bản | PCLK chạy liên tục | PCLK dừng giữa hai lần đọc |
   |---|---:|---:|
   | Normal | 1729 µW | 425 µW |
   | cg_rtl | 424 µW | 127 µW |

   RTL phải được thiết kế để cho phép dừng clock: báo `QACTIVE`, phát hiện trạng thái quiescent, thức dậy khi có START.
6. **Power gating chỉ có lợi khi leakage đáng kể.** Ở sky130 TT 25 °C:
   - Leakage của cả IP chỉ khoảng 40 nW.
   - Bản pg50 (3 domain, switch, isolation) **tốn hơn** bản chỉ có clock gating 36 %, do floorplan nhiều miền làm cây clock dài thêm.

## 2. Đo trước khi tối ưu

Năm chỉ số dưới đây dự báo công suất nghỉ tốt hơn cả diện tích hay số cell:

| Chỉ số | Cách lấy | Normal | cg_rtl row0 | LP f50 |
|---|---|---:|---:|---:|
| Flop không được gate | `LP_I2C/pd/sky130hd/pg/cg_stats.tcl` trên `1_synth.odb` | 208 | 6 | 10 |
| ICG nhận PCLK trực tiếp | `cts_pos.tcl` (sau CTS) | 136 | 30 | 32 |
| Buffer clock trước ICG | `cts_pos.tcl` | 96 | 48 | 52 |
| Điện dung dây clock | `clkcap2.tcl` (SPEF) | 5,7 pF | 4,2 pF | 5,5 pF |
| Công suất nghỉ `en_idle` | tb_power | 1675 µW | 418 µW | 468 µW |

Hai chỉ số đầu đọc được ngay sau synthesis, khoảng 1 phút mỗi lần chạy. Nên đưa chúng vào CI của RTL như một "power lint".

## 3. Quy tắc viết RTL

### R1. Mọi thanh ghi phải có enable; không tính lại ở mọi chu kỳ

Đây là lỗi phổ biến nhất. Thanh ghi được gán lại ở mọi chu kỳ, kể cả khi giá trị không đổi, không có enable, nên tool không gate được. Normal có 208 flop như vậy, tốn 523 µW ở pha nghỉ.

```systemverilog
// Normal (i2c_ctrl.sv): 36 bit giới hạn watchdog tính lại mỗi chu kỳ,
// dù chỉ thay đổi khi phần mềm ghi thanh ghi timing
always_ff @(posedge clk or negedge rst_n)
  if (!rst_n) r_wd_fs <= '0;
  else        r_wd_fs <= min1(tim.scl_low) + min1(tim.scl_high) + min1(tim.tsu_sto);

// cg_rtl: chỉ tính lại sau khi ghi timing (tim_upd = 1 sau reset)
always_ff @(posedge clk or negedge rst_n)
  if (!rst_n)       r_wd_fs <= '0;
  else if (tim_upd) r_wd_fs <= wd_fs_nxt;
```

```systemverilog
// Normal (i2c_in_filter.sv): bộ đếm xoá về 0 ở MỌI chu kỳ không có spike,
// và flop trễ cạnh chép lại giá trị ở mọi chu kỳ
else if (!differ || accept) r_cnt <= 8'd0;       // ghi 0 lên 0: không phải enable
...
else r_filt_d <= r_filt;

// đúng: chỉ enable khi có gì để làm
assign en_f = differ | (r_cnt != 0) | (r_filt_d != r_filt);
```

Các dạng cần tìm khi review: `x <= f(...)` không có `if`, `else x <= 0` chạy mọi chu kỳ, flop trễ (`_d`, `_q`) để phát hiện cạnh, đồng bộ hoá dữ liệu đã đồng bộ, và output debug/IRQ đăng ký mọi chu kỳ.

### R2. Enable phải chính xác (exact)

Enable chỉ bằng 1 khi trạng thái kế tiếp thực sự khác trạng thái hiện tại, hoặc có thể khác.
- **Enable rộng quá** (ví dụ `enable = run`) thì gate rất ít.
- **Enable hẹp quá** là lỗi chức năng.

Viết assertion ngay cạnh từng nhóm và bật khi mô phỏng:

```systemverilog
`ifdef CG_CHECK
  a_cg_b: assert property (@(posedge clk) disable iff (!rst_n) !en_b |-> (nxt_b == q_b));
`endif
```

`cg_rtl` có một assertion như vậy cho mỗi nhóm và chạy qua toàn bộ regression (smoke + UVM). Đây là cách duy nhất để vừa viết enable chặt vừa không làm hỏng chức năng.

### R3. Gom thanh ghi thành ít nhóm lớn, mỗi nhóm một enable

Tool chèn **một ICG cho mỗi enable khác nhau**. Viết từng thanh ghi với enable riêng thì sinh nhiều ICG nhỏ ở lá. Chân CLK của các ICG đó toggle ở mọi chu kỳ, và CTS phải kéo cây clock luôn chạy tới từng ICG.

| | Normal | cg_rtl row0 |
|---|---|---|
| Số ICG | 136 (mỗi byte lane, mỗi hàng FIFO một cái) | 30 (gom theo chức năng) |
| Cây clock + ICG ở pha nghỉ | 1141 µW | 379 µW |

Cách gom:
- **Thanh ghi cấu hình:** gom theo chức năng (timing, target, misc), enable = APB write vào nhóm. Byte lane không được ghi thì giữ giá trị bằng phép chọn AND/OR (`wr_merge`).
- **Thanh ghi trạng thái nhỏ** (cờ 1–3 bit): gom chung với nhau. Một nhóm nhỏ hơn ngưỡng `-min_net_size` của tool sẽ **không được gate**, và còn tốn thêm một mux giữ giá trị.
- **FSM + dữ liệu cập nhật theo cùng sự kiện:** chung một nhóm (`en_b` của controller/target).

### R4. Trong một nhóm, không viết nhánh "giữ giá trị" riêng cho từng thanh ghi

`if (x) r <= v;` bên trong khối của nhóm tạo một mux phản hồi riêng cho `r`. Yosys (`opt_dff`) và DC nhận mux này thành enable riêng, tách nhóm ra; phần bị tách nếu nhỏ hơn ngưỡng sẽ không được gate. Thay vào đó, viết giá trị kế tiếp bằng phép chọn không quay về chính thanh ghi theo dạng `if`:

```systemverilog
always_ff @(posedge clk or negedge rst_n)
  if (!rst_n)    begin r_state <= IDLE; r_byte <= '0; end
  else if (en_b) begin r_state <= state_nxt; r_byte <= byte_nxt; end   // MỘT enable -> MỘT ICG

assign state_nxt = state_t'(({4{state_chg}} & state_new) | ({4{~state_chg}} & r_state));
assign abort_nxt = ~(go_idle | cmpl) & (abort_acc | r_abort);           // set/clear 1 bit
```

### R5. Chọn độ mịn gating theo tần suất cập nhật dữ liệu

Từ số đo ở 50 MHz:
- Một flop nhận clock ở mọi chu kỳ tốn khoảng **2–2,5 µW**.
- Một ICG lá thêm vào tốn khoảng **3 µW**, chưa kể chân CLK của chính nó và phần cây clock dẫn tới nó.

Tách một nhóm N flop có duty `d` (tỉ lệ chu kỳ nhóm nhận clock) thành m nhóm con, mỗi nhóm con duty d/m:

```
tiết kiệm ≈ N · 2,3 µW · d · (1 − 1/m)
chi phí   ≈ (m − 1) · 3 µW
```

Chỉ nên tách khi **N·d lớn**: dữ liệu cập nhật thường xuyên và mỗi lần chỉ chạm một phần nhóm.

- **Ví dụ FIFO của I2C:** push khoảng 1 lần mỗi 1000 chu kỳ, nên `d ≈ 0,001`. Gate từng hàng (row1) chỉ tiết kiệm phần mux, còn 60 ICG thêm tốn khoảng 160 µW. **Một ICG cho cả FIFO (row0) thắng ở mọi phase.**
- **Ví dụ ngược lại:** FIFO của DMA tốc độ cao (push gần mỗi chu kỳ) thì gate từng hàng lại có lợi.

### R6. Thanh ghi "phản chiếu" (status, output, debug, IRQ): enable = giá trị thay đổi

```systemverilog
always_ff @(posedge PCLK or negedge PRESETn)
  if (!PRESETn)                     r_status <= '0;
  else if (status_nxt != r_status)  r_status <= status_nxt;
```

- Phải trả một comparator, khoảng 0,5 cổng mỗi bit.
- Đổi lại, flop chỉ nhận clock khi giá trị đổi. Với output pad và debug bus thì giá trị gần như không bao giờ đổi.
- `cg_rtl` áp dụng cho 38 bit (pad, Q-Channel, `debug_*`, IRQ). LP dùng `lp_sgreg` cho cùng mục đích.

### R7. Bộ đếm và timer dừng khi giá trị không còn được ai đọc

- Bộ đếm bus-idle dừng khi đã vượt mọi ngưỡng so sánh.
- Bộ đếm timeout dừng sau khi đã báo timeout.
- Bộ đếm pha dừng khi FSM đang chờ.

Một bộ đếm 16 bit chạy tự do tốn khoảng 40 µW ở 50 MHz, tức bằng cả IP cg_rtl lúc nghỉ trừ cây clock gốc. Trong Normal, ba ICG còn mở ở pha nghỉ đều là bộ đếm như vậy (bus monitor 40 flop, DMA 6 flop).

### R8. Gate ở gốc khi kiến trúc cho phép, nhưng không bắt buộc

ICG đặt tay ở gốc một khối (LP: `cfg_clk` mở khi có APB write, ICG domain cho cả controller) cắt cả nhánh cây clock phía sau. Đây là điều synthesis không tự làm được. Tuy vậy, phép thử với cg_rtl cho thấy:
- Áp dụng R1–R7 với **ít nhóm lớn** đạt được **phần cây luôn chạy nhỏ bằng hoặc nhỏ hơn LP**: 48 buffer, 30 ICG, 6 flop, so với 52 / 32 / 10 của LP.
- Công suất **thấp hơn LP 9 %** mà không cần cell thư viện nào trong RTL. RTL vẫn độc lập công nghệ, và DFT dùng được ICG có scan enable của tool.

Chỉ dùng ICG đặt tay khi cần những thứ synthesis không suy ra được:
- gate theo trạng thái hệ thống (domain tắt, module disabled);
- gate trước một nhánh lớn có nhiều enable con;
- điều khiển cho power gating.

### R9. Thiết kế cho phép SoC dừng clock

Đây là quy tắc có tác dụng lớn nhất trong tb_real. Các phần IP cần có:
- **Phát hiện quiescent chính xác:** FIFO rỗng, FSM idle, không có giao dịch đang treo. Sai ở đây gây deny vô hạn hoặc mất dữ liệu.
- **`QACTIVE` từ logic không cần PCLK chạy, hoặc chạy được ở PCLK chậm:** START trên bus phải đánh thức IP kịp trước khi byte địa chỉ kết thúc (tHD;STA).
- **Trạng thái và FIFO được giữ nguyên khi PCLK dừng:** không cần retention, vì chỉ dừng clock chứ không cắt nguồn.

| Use case (50 MHz, µW) | PCLK chạy | Q_STOPPED khi rảnh |
|---|---:|---:|
| Sensor hub, Normal / cg_rtl / LP | 1729 / 424 / 468 | 425 / 127 / 132 |
| Target SMBus, Normal / cg_rtl / LP | 1706 / 405 / 450 | 911 / 224 / 245 |

### R10. Giảm toggle của logic tổ hợp: tác dụng nhỏ, chỉ làm sau R1–R9

- **Operand isolation đầu vào bus chia sẻ:** chặn PADDR/PWDATA/PSTRB bằng PSEL.
  - Khi PCLK đã dừng, phần còn lại của IP chỉ toggle do bus APB của slave khác. Phần này còn 17 / 12 / 7 µW (Normal / cg_rtl / LP).
  - LP thấp nhất. Phần này gồm buffer đầu vào và chính các cổng isolation, nên cách ly càng gần port, ít buffer trên đường vào càng tốt.
- **Dùng chung comparator và bộ cộng** thay vì nhân bản (controller của cg_rtl: 2 comparator thay cho 8 ngưỡng).
- **Mã trạng thái FSM ít toggle:** Gray hoặc binary có chủ đích, `(* fsm_encoding = "none" *)` để tool không mã hoá lại.
- **Datapath và bộ nhớ không cần reset:** giảm diện tích và tải trên cây reset.

### R11. Đánh đổi diện tích

Gom nhóm lớn đổi ICG lấy mux giữ giá trị trên các flop không được ghi:
- `cg_rtl` row0 lớn hơn Normal 15 % khi synthesis và 10 % sau P&R.
- Leakage tăng khoảng 1 nW, không đáng kể ở TT 25 °C.

Ở công nghệ hoặc corner leakage lớn (FinFET nóng, 125 °C), cần cân lại R5 với leakage của mux.

### R12. Power gating là quyết định kiến trúc, không phải quy tắc RTL

Chỉ cân nhắc power gating khi leakage của khối chiếm phần đáng kể của năng lượng trong mission profile, tức là thời gian tắt dài × leakage lớn. Khi đó RTL cần:
- isolation clamp cho mọi output của domain;
- PMU tạo trình tự isolation → reset → stop clock → switch;
- quy tắc không có retention: domain chỉ tắt ở trạng thái reset.

Ở IP này và công nghệ này, power gating làm tăng công suất (pg50 so với f50).

## 4. Checklist review RTL

| # | Câu hỏi | Công cụ kiểm tra |
|---|---|---|
| 1 | Có thanh ghi nào gán ở mọi chu kỳ không? (trừ synchronizer) | `cg_stats.tcl`: "none" ≈ số flop synchronizer |
| 2 | Mỗi enable có assertion `!en \|-> nxt == q` không? | mô phỏng với `+define+CG_CHECK` |
| 3 | Số ICG sau synthesis có xấp xỉ số nhóm theo thiết kế không? | `synth_stat.txt` (`dlclkp`) |
| 4 | Có nhóm nào nhỏ hơn `min_net_size`, hoặc bị tách vì nhánh "giữ giá trị" không? | ICG thực tế > dự kiến; flop "DFFE" còn lại |
| 5 | Có bộ đếm nào chạy khi không ai đọc không? | VCD: GCLK toggle ở pha nghỉ (`icg_duty.py`) |
| 6 | Status/output/debug có self-gating không? | review |
| 7 | IP có cho dừng PCLK khi rảnh không (Q-Channel/LPI, CG request)? | testbench có pha Q_STOPPED |
| 8 | Đầu vào bus chia sẻ có operand isolation không? | pha "APB bận cho slave khác" |
| 9 | Đo bằng stimulus giống sử dụng thực tế, không chỉ kịch bản dày đặc? | tb_real |

## 5. Quan hệ với option của tool

Chi tiết xem `power_study/README.md` mục 3. Tóm tắt:

- **Clock gating của synthesis** (`INFER_CLKGATES`) là điều kiện cần để các quy tắc trên có tác dụng. Không có nó, enable của RTL chỉ thành mux, flop vẫn nhận clock ở mọi chu kỳ.
- **`-min_net_size`** chỉ đổi kết quả ở mép:
  - RTL tốt có ít nhóm nhỏ nên gần như không nhạy với ngưỡng này;
  - RTL Normal nhạy hơn vì có nhiều enable lẻ.
- **ABC area mode, power recovery của OpenROAD, CTS low-power** tác động vào logic và buffer, tức phần vốn đã nhỏ. Chúng không bù được một RTL có hàng trăm flop nhận clock ở mọi chu kỳ.
