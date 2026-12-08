# apb_i2c low-power RTL (lp_rtl)

Đây là phiên bản low-power của IP `apb_i2c` v2.2.0. Nó giữ nguyên port, bản đồ thanh ghi và hành vi. Với tham số mặc định, mọi port có hành vi giống hệt bản gốc ở `rtl/` theo từng chu kỳ.

Thư mục này gồm:

| Thư mục | Nội dung |
|---|---|
| `rtl/` | RTL SystemVerilog. File list là `rtl/lp_rtl.f`, dùng với `vlog -F`. |
| `constraints/apb_i2c_lp.sdc` | Ràng buộc timing cho OpenSTA/OpenROAD (SDC chuẩn). |
| `upf/apb_i2c_lp.upf` | Power intent đầy đủ theo IEEE 1801-2015: domain, switch, isolation và power state. |
| `upf/apb_i2c_lp_openroad.upf` | Tập con mà OpenROAD `read_upf` đọc được. |

---

## 1. Tóm tắt nghiên cứu: công suất của một IP I2C nằm ở đâu?

### 1.1. Đặc điểm tải

I2C là bus chậm: SCL ≤ 100 kHz/400 kHz/1 MHz (Hs: 3.4 MHz), trong khi PCLK thường từ 50 đến 200 MHz. Vì vậy mỗi bit trên bus kéo dài **hàng trăm chu kỳ PCLK**. Trong thời gian đó, gần như toàn bộ flop của IP **không đổi giá trị**, nhưng ở thiết kế "mọi flop chạy PCLK" chúng vẫn nhận clock ở mỗi cạnh.

Ước lượng ở bản gốc (FIFO_DEPTH = 16):
- IP có khoảng 1450 flop.
- Khoảng 75 % trong số đó là bộ nhớ FIFO và thanh ghi cấu hình, vốn chỉ đổi khi có ghi APB hoặc push FIFO.
- Phần thực sự hoạt động theo bus là bộ đếm pha, FSM và bộ lọc, chỉ khoảng 100 flop.

Do đó, công suất động bị chi phối bởi **cây clock và chân clock của flop** chứ không phải bởi logic tổ hợp. Đây là kết luận chung của các khảo sát về công suất ở mức RT (Benini & De Micheli 1998; Keating et al., *Low Power Methodology Manual*, 2007). Clock gating là kỹ thuật có hiệu quả lớn nhất cho loại IP ngoại vi này.

Ở trạng thái nghỉ (không có giao dịch, IP được bật hoặc tắt), công suất tĩnh (leakage) chiếm ưu thế. Chỉ **power gating** (tắt nguồn domain) mới giảm được leakage. Clock gating, kể cả gating PCLK qua Q-Channel, không làm được điều đó.

### 1.2. Các phương pháp đã khảo sát và lựa chọn

| Phương pháp | Nguồn / thực hành | Áp dụng trong lp_rtl |
|---|---|---|
| Clock gating bằng ICG (latch + AND) | LPMM ch.3; mọi thư viện chuẩn đều có cell ICG | `lp_icg`, cài trực tiếp trong RTL để không phụ thuộc tool |
| Viết RTL kiểu "enable" để tool tự chèn ICG | Yosys `clockgate`, Genus/DC `insert_clock_gating` | Mọi nhóm thanh ghi đều có enable tường minh; với `CG_EN=0`, enable thành mux nên tool vẫn suy ra được |
| Clock gating nhiều cấp (hierarchical) | Wimer & Koren, TVLSI 2014 | Root ICG cho ghi CSR, root ICG cho ghi FIFO, ICG cho cả domain |
| Gating theo hàng bộ nhớ (row/word gating) | thiết kế register-file / SCM | FIFO: mỗi hàng có một ICG, chỉ hàng đang ghi nhận clock |
| Data-driven / self-gating (XOR) | Wimer & Koren 2014 | `lp_sgreg` cho flop ngõ ra, debug, IRQ và PMU |
| Enable chính xác ("exact"), có kiểm chứng | phương pháp gating dựa trên ODC/STC | Mỗi nhóm có assertion `LP_CG_CHK`: gate đóng ⇒ next-state = state |
| Bộ đếm dừng sớm khi giá trị không còn quan sát được | tối ưu ODC (observability don't care) | Bộ đếm idle (bus mon), bộ đếm pha khi stall (ctrl), bộ đếm SCL-low (tgt) |
| Cô lập toán hạng (operand isolation) | Münch et al., DATE 2000 | APB `PADDR/PWDATA/PSTRB` bị ép về 0 khi `PSEL=0`; PRDATA = 0 ngoài lúc đọc |
| Chia sẻ tài nguyên (resource sharing) | Chandrakasan/Brodersen | 8 bộ so sánh 18 bit của controller được thay bằng 2 bộ, chọn ngưỡng theo state |
| Mã hóa FSM ít toggle | Tsui, Pedram, Despain, TCAD 1994 | Các cặp chuyển trạng thái thường gặp (LOW↔HIGH, RX↔RXACK, TX↔TXACK) chỉ khác nhau 1 bit |
| Bộ nhớ bằng latch (SCM) | Teman et al., TODAES 2016 | `MEM_LATCH=1`: storage FIFO dùng latch, nhỏ hơn và leakage thấp hơn |
| Gating PCLK ở mức SoC | Arm LPI Q-Channel (IHI 0068) | Giữ nguyên `i2c_qch` |
| Power gating + isolation + UPF | IEEE 1801-2015; LPMM ch.4–6 | `PG_EN=1`: tắt PD_CTRL và PD_TGT, có PMU tự động |
| Retention | LPMM ch.5 | **Không cần**: chỉ tắt khi trạng thái tái tạo được bằng reset (xem 3.3) |
| Đa ngưỡng Vt, DVFS | flow PD | Không làm ở RTL; xem mục 6 |

---

## 2. Phân tích chế độ hoạt động → power state

| Chế độ của IP | Khối cần chạy | Khối có thể tắt |
|---|---|---|
| Tắt (`CTRL.EN=0`), hoặc bật mà không có giao dịch | regs (để đọc/ghi) | toàn bộ controller, target; clock của bus monitor |
| Chỉ dùng controller (TGT_EN = 0) | regs, bus mon, controller + CMD/CRX | target + TTX/TRX |
| Chỉ dùng target (đợi được gọi địa chỉ) | regs, bus mon, target + FIFO target | controller + CMD/CRX (khi không có lệnh) |
| Controller và target cùng hoạt động | tất cả | – |
| SoC dừng PCLK (Q-Channel Q_STOPPED) | không gì cả (chỉ QACTIVE tổ hợp) | clock của tất cả |

Từ đó IP có **3 power domain** và **4 power state × 2 clock state**:

```
            +------------------- PD_AON (VDD) -------------------+
  APB  ---->| i2c_regs  i2c_in_filter x2  i2c_bus_mon  i2c_dma_ch|
  DMA  <--->| i2c_qch   i2c_pmu x2  output / debug flops         |
  Q-ch <--->|      |  iso(clamp0)  ^             |  iso(clamp0) ^ |
            +------|---------------|-------------|--------------|-+
                   v               |             v              |
          +-- PD_CTRL (VDD_CTRL) --+   +-- PD_TGT (VDD_TGT) ----+
          | i2c_ctrl, CMD, CRX FIFO|   | i2c_tgt, TTX, TRX FIFO |
          +------------------------+   +------------------------+
               ^ SW_CTRL (header)           ^ SW_TGT (header)
```

| Power state | PD_AON | PD_CTRL | PD_TGT | Khi nào |
|---|---|---|---|---|
| ALL_ON | ON | ON | ON | Controller và target cùng làm việc |
| CTRL_ONLY | ON | ON | OFF | Giao dịch controller; target tắt và FIFO target rỗng |
| TGT_ONLY | ON | OFF | ON | Target được bật; không còn lệnh controller |
| CORE_OFF | ON | OFF | OFF | IP nghỉ hoặc tắt |

Clock state đi kèm:
- **RUN_ACTIVE**: các nhóm thanh ghi chỉ nhận clock khi có sự kiện.
- **RUN_IDLE**: cây clock chạy nhưng hầu như mọi ICG đều đóng.
- **Q_STOPPED**: PCLK bị gate ở SoC.

---

## 3. Kiến trúc low-power

### 3.1. Clock gating (luôn có khi `CG_EN=1`)

| Khối | Nhóm gating | Enable (điều kiện cho clock chạy) |
|---|---|---|
| `i2c_regs` | Root `cfg_clk`, rồi mỗi trường/byte-lane một `lp_greg` | Chỉ trong chu kỳ ghi APB, và chỉ cho đúng lane có PSTRB |
| `i2c_regs` | INTR_STAT, CSTAT, DMA_STAT, ABORT, BUSCLR, DMA_EN, TSTAT | Có sự kiện HW, có W1C/W1S, hoặc SWRST |
| `i2c_regs` | Flop IRQ | Self-gated (chỉ khi giá trị đổi) |
| `i2c_sync_fifo` | Con trỏ | flush, push hoặc pop |
| `i2c_sync_fifo` | Storage | Root theo push, rồi ICG riêng của hàng `wptr` |
| `i2c_in_filter` | Bộ đếm và mức đã lọc | Chỉ khi ngõ vào khác mức đã lọc hoặc bộ đếm ≠ 0; bộ đồng bộ 2-FF chạy clock tự do |
| `i2c_bus_mon` | I (idle), T (timeout), S (trạng thái + first-byte) | I và T chỉ khi đang đếm; S chỉ khi có cạnh SCL/SDA, khi vượt ngưỡng, hoặc khi EN đổi |
| `i2c_ctrl` | A (bộ đếm pha 17 b) | Khi đang đếm; đóng băng khi stall chờ lệnh |
| `i2c_ctrl` | B (FSM + byte engine) | Chỉ ở chu kỳ có quyết định (vài chu kỳ mỗi bit) |
| `i2c_ctrl` | W (watchdog STOP 36 b) | Chỉ sau khi ghi thanh ghi timing |
| `i2c_tgt` | A (bộ đếm SCL-low) | Khi giá trị còn có ý nghĩa |
| `i2c_tgt` | B (FSM) | Sự kiện bit hoặc byte |
| `i2c_tgt` | C (cấu hình chốt lúc START) | Chỉ ở START |
| `i2c_dma_ch` | Một nhóm | Handshake đang diễn ra, phát request, hoặc gỡ chặn DENY |
| `i2c_pmu` | Một nhóm | Self-gated |
| Top | Flop ngõ ra pad, debug, `r_qch_busy` | Self-gated |
| `*_dom` (`PG_EN=1`) | ICG cho toàn domain | `clk_en` từ PMU |

**Nguyên tắc "exact gating"**: enable của mỗi nhóm được suy ra từ chính các điều kiện next-state. Gate đóng đúng vào những chu kỳ mà mọi thanh ghi trong nhóm giữ nguyên giá trị. Vì vậy mạch có gating và mạch không gating cho kết quả giống nhau theo từng chu kỳ. Điều này được kiểm chứng trong mô phỏng bằng `+define+LP_CG_CHECK`: mỗi nhóm có một assertion `!en |-> nxt == q`.

**Thay đổi để ODC lộ ra** (giá trị bên trong khác bản gốc, nhưng hành vi ở port giống hệt):
- Bộ đếm idle của bus monitor bão hòa ngay khi đã vượt cả IDLE_VAL lẫn TBUF.
- Bộ đếm pha của controller dừng khi SCL-low đã vượt cả THD_DAT lẫn SCL_LOW mà vẫn chờ lệnh (CMD_STALL).
- Bộ đếm SCL-low của target không đếm khi target không tham gia giao dịch, và dừng sau THD_DAT.
- Giới hạn watchdog STOP chỉ được tính lại khi ghi TIM_SCL/TIM_STO/HS_SCL/HS_STO (cổng mới `tim_wr`), thay vì tính lại mỗi chu kỳ.

### 3.2. Giảm switching ngoài clock

- **Cô lập toán hạng APB**: `PADDR`, `PWDATA` và `PSTRB` bị AND với `PSEL` (và `PWRITE`). Khi bus APB dùng chung đang truyền cho slave khác, bộ giải mã địa chỉ, mux đọc và đường dữ liệu ghi của IP không toggle. PRDATA = 0 ngoài lúc đọc.
- **Chia sẻ bộ so sánh** trong controller: hai bộ so sánh `gtA`/`geB`, ngưỡng được chọn theo state. Chỉ 2 bộ so sánh toggle theo bộ đếm, so với 8 bộ ở bản gốc.
- **Mã FSM ít toggle**: với mã gốc, mỗi nửa chu kỳ SCL đổi 1 đến 3 bit state; với mã mới chỉ đổi 1 bit.
- **Flop không reset** cho storage FIFO: cell nhỏ hơn, không cần cây reset.

### 3.3. Power gating (`PG_EN=1`)

`i2c_pmu` (một bộ cho mỗi domain) chạy tuần tự như sau:

```
P_ON --(không cần trong PG_HYST chu kỳ)--> P_ISO --> P_OFF --(cần)--> P_UP --(PG_PWRUP)--> P_RST --> P_ON
              ^------------------------(cần lại)--------'
```

Các ngõ ra `iso_en`, `dom_rst_n`, `clk_en` và `sw_on` đều lấy trực tiếp từ flop. Thứ tự là: bật isolation, rồi reset và tắt clock, rồi tắt switch. Khi bật lại thì đi ngược lại.

**Khi nào domain "cần"** (`need`):

| Domain | Luôn xét (tín hiệu AON) | Thêm khi domain đang ON |
|---|---|---|
| PD_CTRL | ghi CMD; ghi CTRL đặt ABORT/BUSCLR; ABORT/BUSCLR đang chờ | `stay_on` (FSM chưa ở điểm bất động idle), CMD hoặc CRX khác rỗng |
| PD_TGT | ghi TTXDATA; ghi CTRL với EN = TGT_EN = 1; `CTRL.EN & TGT_EN` | `stay_on`, TTX hoặc TRX khác rỗng |

**Đánh thức**: truy cập APB cần đến một domain đang tắt bị giữ bằng `PREADY = QACCEPTn & ~r_pg_hold`, tức là có wait state cho tới khi domain ON. Đọc thì không cần đánh thức, vì domain đã tắt có FIFO rỗng và status bằng 0, đúng bằng giá trị clamp của isolation.

**Vì sao không cần retention**:
1. Domain chỉ tắt khi FSM ở điểm bất động idle và mọi FIFO rỗng. Ở trạng thái đó, giá trị ngõ ra bằng giá trị ngõ ra sau reset.
2. Hai trạng thái phải giữ qua giao dịch đã được chuyển về PD_AON:
   - **TSTAT** nằm trong `i2c_regs`.
   - **Lịch sử "đã thấy byte địa chỉ" và tag Sr** của target được tái tạo trong `i2c_bus_mon` bằng một bản sao bit-exact của việc nhận byte địa chỉ.
3. Cấu hình của target được chốt lại ở mỗi START.
4. Giới hạn watchdog được tính lại sau reset vì `r_wd_upd` có giá trị reset là 1.

**Ranh giới domain**: mọi ngõ ra của domain đều theo dạng "active-high, mặc định 0" (ví dụ `cmd_nempty` thay cho `cmd_empty`). Nhờ đó chỉ cần **một chiến lược isolation clamp-0** cho mỗi domain. Trên sky130, cell tương ứng là `lpflow_inputiso0p` (X = A & !SLEEP).

---

## 4. Tham số và define

| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `CG_EN` | 1 | 0 = bỏ toàn bộ ICG (enable trở thành mux), dùng để so sánh A/B cùng RTL |
| `PG_EN` | 0 | 1 = power gating PD_CTRL/PD_TGT; cần UPF hoặc `LP_RTL_ISO` |
| `PG_HYST` | 32 | Số chu kỳ không cần trước khi tắt domain (1..256) |
| `PG_PWRUP` | 4 | Số chu kỳ từ khi bật switch đến khi nhả reset (1..256) |
| `MEM_LATCH` | 0 | 1 = storage FIFO bằng latch (SCM) |

| Define | Ý nghĩa |
|---|---|
| `LP_CG_CHECK` | Bật các assertion kiểm chứng clock gating (chỉ dùng khi mô phỏng) |
| `LP_ICG_SKY130` / `LP_ICG_GF180` / `LP_ICG_IHP` | Map `lp_icg` sang cell ICG của PDK (cần kiểm tra lại tên chân theo liberty) |
| `LP_ISO_SKY130` | Map `lp_iso` sang `sky130_fd_sc_hd__lpflow_inputiso0p_1` |
| `LP_RTL_ISO` | Chèn isolation trong RTL thay vì từ UPF |
| `LP_DFT` | Thêm port `dft_cg_te` (test enable của mọi ICG) |

**Khác biệt so với bản gốc khi `PG_EN=1`** (đây là chủ ý, không phải lỗi):
- Các truy cập đánh thức có thêm wait state, nên assertion `A_PREADY` (`PREADY === QACCEPTn`) trong `uvm_tb/tb/i2c_ip_sva.sv` sẽ báo lỗi.
- Q-Channel không accept trong lúc PMU đang chuyển trạng thái.

**`MEM_LATCH=1`**: dữ liệu ghi vào hàng FIFO đi qua latch trong nửa chu kỳ thấp của clock, tạo đường timing nửa chu kỳ (latch → flop đọc). OpenSTA tự xử lý time borrowing.

---

## 5. Cách đánh giá với tool mã nguồn mở

### 5.1. Mô phỏng và kiểm chứng

```
vlog -sv -lint +define+LP_CG_CHECK -F lp_rtl/rtl/lp_rtl.f
```

Testbench gốc (smoke và UVM) chạy được mà không cần sửa, vì port list giống hệt; chỉ cần thay `rtl/rtl.f` bằng `lp_rtl/rtl/lp_rtl.f`.

Để có dynamic power theo mode, xuất VCD hoặc SAIF cho từng kịch bản (idle, controller, target, DMA, Q_STOPPED). Tham số được override bằng `vopt -G`, ví dụ `-GCG_EN=0` cho bản baseline và `-GPG_EN=1` cho bản power gating.

### 5.2. Tổng hợp (Yosys)

Yosys không đọc trực tiếp SystemVerilog dùng package/struct. Có hai cách:
- dùng plugin **yosys-slang**: `read_slang -F lp_rtl/rtl/lp_rtl.f --top apb_i2c -D LP_ICG_SKY130`;
- hoặc chuyển trước bằng **sv2v**.

```
synth -top apb_i2c -flatten          # hoặc giữ hierarchy u_ctrl_dom/u_tgt_dom khi PG_EN=1
dfflibmap -liberty $LIB
abc -liberty $LIB -D 10000
```

Nếu muốn tool tự chèn ICG thay cho `lp_icg`: đặt `CG_EN=0` (enable trở thành mux), rồi chạy lệnh `clockgate -liberty $LIB` của Yosys ([tài liệu](https://yosyshq.readthedocs.io/projects/yosys/en/v0.52/cmd/clockgate.html)) để tool gom flop theo enable. Kết quả này là baseline cho mức "tool tự suy ra" để so với mức "RTL tường minh".

### 5.3. P&R và power (OpenROAD / OpenSTA)

- Ràng buộc: `constraints/apb_i2c_lp.sdc`.
- Với `PG_EN=1`: `read_upf -file upf/apb_i2c_lp_openroad.upf` ([OpenROAD UPF](https://openroad.readthedocs.io/en/latest/main/src/upf/README.html)). Cần thêm PDN có lưới riêng cho VDD_CTRL và VDD_TGT, và `set_domain_area` theo floorplan.
- Công suất: `read_vcd -scope tb_top/dut <file.vcd>` (hoặc `read_saif`), sau đó `report_power`. Chạy một lần cho mỗi VCD của mỗi mode.
- Leakage theo power state, tính tay từ `report_power` của từng instance:
  P_leak = P_AON + r_CTRL·P_CTRL + r_TGT·P_TGT,
  trong đó r là tỉ lệ thời gian domain ON, đo từ VCD qua `u_pmu_*/ready`.

**Các so sánh nên làm**:

| A/B | Cấu hình | Đo được |
|---|---|---|
| 1 | `rtl/` gốc ↔ `lp_rtl` với `CG_EN=0` | Hiệu quả của các thay đổi không phải clock (ODC, operand isolation, FSM) |
| 2 | `CG_EN=0` ↔ `CG_EN=1` | Hiệu quả của clock gating |
| 3 | `CG_EN=0` + Yosys `clockgate` ↔ `CG_EN=1` | Gating tường minh so với gating do tool suy ra |
| 4 | `MEM_LATCH` 0 ↔ 1 | Diện tích và leakage của storage |
| 5 | `PG_EN` 0 ↔ 1 (cùng VCD) | Leakage theo residency của các power state |

---

### 5.4. Trạng thái kiểm chứng (Questa 10.7c, TB gốc không sửa)

| Cấu hình | Smoke (`tb/smoke`) | UVM regression (`regress.list`) |
|---|---|---|
| Mặc định + `LP_CG_CHECK` | 342/342 | 298/298, không có lỗi `LP_CG_CHK` |
| `CG_EN=0` | 342/342 | – |
| `MEM_LATCH=1` | 342/342 | – |
| `PG_EN=1` | 342/342 (27 lần tắt domain) | 103/298. 195 test lỗi, nhưng **chỉ** do `SVA_PREADY` (wait state khi đánh thức); scoreboard và các check khác đều đúng |
| `PG_EN=1` + `LP_RTL_ISO` | 342/342 | – |

## 6. Hướng mở rộng

- **Clock kernel / prescaler**: chạy controller và target bằng clock chậm (vài MHz) tách khỏi PCLK. Đây là thay đổi kiến trúc (CDC) nên có thể làm thay đổi hành vi so với spec hiện tại.
- **Wake-on-address**: giữ PD_TGT tắt cả khi target đang bật, và chỉ bật khi bus monitor so khớp địa chỉ. Tuy nhiên ACK phải được đưa ra trong vòng THD_DAT, nên cần PG_PWRUP rất nhỏ hoặc phải stretch SCL ngay ở bit ACK.
- **DVFS / PCLK thấp hơn**: số chu kỳ trong thanh ghi timing tỉ lệ với f(PCLK), nên PCLK thấp làm giảm công suất gần như tuyến tính.
- **Multi-Vt**: dùng cell HVT cho PD_AON (gần như không có đường timing tới hạn), và LVT chỉ cho đường APB → PRDATA.
- **Retention**: nếu muốn tắt domain khi FIFO còn dữ liệu, cần retention flop hoặc SRAM retention, kèm `set_retention` trong UPF.

## Tài liệu tham khảo

- L. Benini, G. De Micheli, *Dynamic Power Management*, Kluwer 1998; L. Benini et al., "Glitch power minimization by selective gate freezing", TVLSI 2000.
- M. Keating, D. Flynn, R. Aitken, A. Gibbons, K. Shi, *Low Power Methodology Manual*, Springer 2007.
- IEEE Std 1801-2015, *Unified Power Format (UPF) 3.0*.
- Arm, *AMBA Low Power Interface Specification* (IHI 0068).
- A. Teman et al., "Power, Area, and Performance Optimization of Standard Cell Memory Arrays Through Controlled Placement", ACM TODAES 2016.
- S. Wimer, I. Koren, "Design Flow for Flip-Flop Grouping in Data-Driven Clock Gating", IEEE TVLSI 2014.
- M. Münch et al., "Automating RT-Level Operand Isolation to Minimize Power Consumption in Datapaths", DATE 2000.
- C.-Y. Tsui, M. Pedram, A. Despain, "Low-Power State Assignment Targeting Two- and Multilevel Logic Implementations", IEEE TCAD 1994.
- NXP UM10204, *I2C-bus specification and user manual*.
- Yosys `clockgate`: https://yosyshq.readthedocs.io/projects/yosys/en/v0.52/cmd/clockgate.html
- OpenROAD UPF: https://openroad.readthedocs.io/en/latest/main/src/upf/README.html
