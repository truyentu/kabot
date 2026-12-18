# CHAR-01 — Profile behavior và independent oracle specification
Trạng thái: OBSERVED_SOURCE_AND_EXPECTED_PROPOSAL — executable characterization NOT_EXECUTED
Last updated: 2026-11-22

Đọc cùng [source map](CHAR-01-motion-source-map.md), [module-fit](CHAR-01-module-fit.md), [evidence](../../debug_output/CHAR-01/source-evidence.json). Source IDs/ranges có cùng nghĩa; mọi case dưới đây chưa chạy, không phải accepted contract hoặc implementation instruction hiện tại.

## OBSERVED_IN_SOURCE — scalar domain/state
- S01:49–65 và S02:41–118: q0/q1, v0/v1 magnitudes>=0, V/A/J>0; inputs finite, v0/v1<=V, displacement subtraction phải finite. Direction từ q1-q0; a0=a1=0. Đây là monotonic accelerate/cruise/decelerate family, không general reversal-within-segment hoặc arbitrary boundary acceleration.
- S02:81–90: equal positions chỉ valid nếu both boundary speeds=0, duration=0. D>0 nhưng boundary transition không fit có thể reject (S02:142–147); không biến mọi input finite thành feasible.
- S02:124–207: durations triangular/trapezoidal ramps, cruise hoặc100-iteration peak solve; negative phase duration được clamp zero; tổng duration và integrated endpoint/velocity/acceleration được kiểm trước valid. Không chứng minh monotonicity/optimality của solver từ comment.
- S01:95–130: object có mutable planning inputs/state; evaluate const chỉ đọc. Future publish immutable snapshot cần lifetime/concurrency rule; comment thread-safe không cho phép plan/evaluate đồng thời.
- S02:269–304: invalid evaluate trả stored start và zeros; finite time<=0 trả start, time>=T trả end, exact endpoint jerk=0. Không explicit reject nonfinite time; hậu quả runtime chưa chạy. Failed-plan output không có nghĩa là safe HOLD hoặc trajectory hợp lệ.
- Endpoint clamp làm evaluate(T) tự trả target; cần kiểm integrated terminal và T-minus, không dùng evaluate(T)==target làm bằng chứng duy nhất.

## OBSERVED_IN_SOURCE — coordinator/caller
| Chủ đề | Hành vi đọc được | Evidence / giới hạn |
|---|---|---|
| Units | Scalar unit-agnostic với q=U,v=U/s,a=U/s²,j=U/s³; test minh họa mm. PTP caller/config dùng degrees, period ms | S01:32–65; S08:35–43; S03:103–124; S05:323–335; không xác minh mọi provider |
| Boundary speed | Per-moving-axis Double-S PTP truyền v0=v1=0 | S04:84–93; scalar broader domain không suy ra blended PTP |
| Static override | f=min(overridePercent/100,1), reject<=0/nonfinite; candidate axis time Ti/f, no acceleration above native | S04:47–53; S04:84–99; override0 không là controlled stop |
| Motion admission | Cần ít nhất một nonzero delta>=minMoveDeg. Subthreshold axis vẫn được plan khi trục khác trigger; stationary axis không cần scalar limits | S04:62–118; không bỏ delta nhỏ khi coordinated move đã hợp lệ |
| Alignment | Max candidate duration ceil lên sample period; tránh numSteps overflow, duration được gán chung | S04:120–145; floating exactness cần kiểm, không tính theo wall clock |
| Sampling | q_i(u)=native_i(u*Ti), output chỉ positions/time/parameter; invalid trả zeros | S04:149–204; v/a/j physical-time phải derive riêng trước tích hợp |
| Scheduler | Fixed sample wait, STOP/driver/override checks, driver setter | S05:743–775; không có online time-parameterization/stop proof |
| Target system | ABI rad/rad_s/ns; loader input degrees và core model rad | N03:30–35; N05:29–35; N07:1–5; conversion phải có authority và kiểm chứng |
| Runtime override | RtCycle target=feedback+(command-feedback)*override, qd scaling | N01:45–55; khác giãn timeline; không tự đặt semantics cho integration |

## EXPECTED_PROPOSAL — independent checks, chưa cấp quyền triển khai
O-A: constant-jerk dynamics theo định nghĩa đạo hàm: a(τ)=a0+jτ; v(τ)=v0+a0τ+jτ²/2; displacement=v0τ+a0τ²/2+jτ³/6. Future oracle phải được cài/kiểm độc lập, không gọi production evaluate hoặc sao chép duration solver. Có thể dùng returned phase durations để kiểm consistency/integration, nhưng như vậy chưa kiểm optimality hoặc phase-duration selection đúng duy nhất.

O-B: independent rest-to-rest four-ramp fixture. Với jerk pattern +J,-J,-J,+J, mỗi ramp τ, integrating O-A cho D=2Jτ³, T=4τ, peak acceleration=Jτ và peak velocity=Jτ². Chỉ dùng khi các peaks dưới A/V; không áp dụng công thức này cho mọi seven-phase profile. Synthetic seed U=rad: q0=0,q1=1,V=2,A=4,J=8,τ=cbrt(1/16). τ<1/2 nên Jτ<4 và Jτ²<2; reverse seed đổi signs của q/v/a/j, time không đổi. Đây là suy dẫn analytic đề xuất, chưa chạy hoặc thay source/test.

O-C: consistency, finiteness và bounds trên từng polynomial phase. Check q/v/a liên tục bằng one-sided limits, including zero-duration phases. Jerk được phép nhảy tại phase boundary; không đòi jerk continuity. Kiểm extrema của v khi a=0 trong phase và a ở endpoints, không chỉ dense sampling. Position monotonic theo direction và bounded giữa q0/q1 khi input thuộc monotonic family. Thêm large-offset/tiny-D để không che cancellation bằng endpoint clamp.

O-D: nếu common time T>=Ti, r=Ti/T thuộc[0,1], chain rule cho v_global=r*v_native,a_global=r²*a_native,j_global=r³*j_native. Time grid k*dt, first/last sample và T không được rút ngắn native duration. Đây là proposed expected invariant cho coordinator sau scalar, không chứng minh live override/stop transients.

O-E: metamorphic tests độc lập với golden: translation của q, reflection direction, consistent unit conversion cho q/v/a/j, time dilation với derivative scaling. Không dùng DH/MA2010 constants hoặc bất kỳ fixture thực nào làm production defaults.

Primary reference cho đầy đủ phase feasibility/optimality vẫn NEEDS_REFERENCE (S01:18–21 mới là author citation). Không có NotebookLM notebook ID được dùng; no network trong fence này. First slice chỉ cần domain/rest-to-rest/integration evidence; không claim Algorithm3.1 conformance hoặc optimality từ O-A..E.

## Proposed tolerance policy — chưa thay accepted test nào
T-N: independent oracle future check dùng scale-aware candidates: εq=1e-9*max(1,|D|) U +8*ULP(max(|q0|,|q1|)); εv=1e-9*max(1,V) U/s; εa=1e-9*max(1,A) U/s²; εj=1e-9*max(1,J) U/s³; εt=1e-12*max(1,T) s. ULP phải theo actual double representation; overflow/underflow hoặc term không finite là unsupported numerical domain, không tự nới tolerance.

Đây là candidate error budget cho bounded synthetic fixtures và seven-phase arithmetic, chưa universal precision guarantee. Trước executable acceptance cần review fixture scales và độc lập xác minh rounding/conditioning, đặc biệt cancellation và phase solve. Không lấy con số source test hoặc source terminal check làm chứng minh accuracy; không nới tolerance sau failure để PASS. Limit inequality dùng numerical error budget đã chốt riêng, không đồng nghĩa cho phép vượt physical safety limit.

T-D: categorical status/admission/finiteness/sign có expected predicate rõ; không tolerance để chấp nhận NaN/Inf hoặc input không hợp lệ. T-P: policy còn mở (invalid sampling/nonfinite time/live stop/override), phải có decision + R2/R3 review trước acceptance, không mặc nhiên dùng fallback cũ.

## Finite case matrix — tất cả NOT_EXECUTED
| Case | Input family | Đại lượng/expected basis độc lập | Tolerance đề xuất | Gap / verification level tương lai |
|---|---|---|---|---|
| CASE-01 | Equal q, rest boundary, positive finite limits | Valid scalar T=0, constant q; O-A trivial | T-D + T-N for returned finite values | Scalar executable; coordinated all-noop invalid là level khác |
| CASE-02 | Equal q với v0 hoặc v1>0 | Reject trong declared monotonic family; không pretend stop | T-D | Scalar domain test; reject không là hardware policy |
| CASE-03 | Synthetic four-ramp seed O-B | T,phase shape,interior q/v/a/j,integrated terminal,T-minus | T-N | Independent analytic seed chưa chạy |
| CASE-04 | O-B phản chiếu/reverse/translated offset | Direction signs/time invariance; O-E | T-N | Thêm large-offset/tiny-D representability decision |
| CASE-05 | D nhỏ/lớn và neighborhoods của A/V regime transitions | Positive finite duration, correct regime theo independent feasibility derivation + O-A/C | T-N | Full duration oracle NEEDS_REFERENCE; consistency subset trước |
| CASE-06 | Every phase boundary, including zero phases | One-sided q/v/a continuity, integrated terminal trước clamp, finite jumps jerk | T-N | Analytic phase limits + nextafter; dense grid không đủ |
| CASE-07 | Bounded long/cruise profile | v/a/j extrema, finite durations, integral displacement, endpoint residual | T-N | Independent extrema/integration; không chỉ evaluate(T) |
| CASE-08 | Unequal nonzero boundary speeds / too-short transition | Signed endpoints; feasible subset vs declared-family rejection | T-D/T-N | Defer broad feasibility oracle đến primary reference |
| CASE-09 | NaN/±Inf từng planning input; limits<=0; speed<0 hoặc>V | Explicit reject/invalid, no accepted plan; O-C domain | T-D | Scalar negative cases; not executed |
| CASE-10 | Finite inputs nhưng subtraction/phase/time overflow hoặc tiny representability | Reject unsupported numerical result; no accepted nonfinite state | T-D | Extreme scales cần bounded input policy; không promise all finite inputs feasible |
| CASE-11 | time<0,0,T-minus,T,T-plus | Source clamp characterization và independent pre-clamp closure | T-N | Extension beyond end với v1>0 chưa là physical continuation policy |
| CASE-12 | sample NaN/±Inf; evaluate trước plan/sau failed replan | Ghi actual legacy behavior; future explicit error/no publish policy candidate | T-P, no NaN tolerance | Sampling policy OPEN; không coi zero fallback là safety action |
| CASE-13 | Replan long→zero→reverse→invalid | No valid flag/phase-state leak; invalid output không được tiêu thụ | T-D/T-N/T-P | Immutable publication/lifetime và failure contract cần chốt |
| CASE-14 | Multi-axis mixed directions + stationary nonzero offsets | O-D common T, endpoint/signs, stationary unchanged; no-op total admission | T-D/T-N | Coordinator future unit, fixed8 không port mặc định |
| CASE-15 | Subthreshold axis với low V/A/J, trục khác trigger | Không drop axis; its constraints vẫn kéo dài common T | T-N | Characterize minMove threshold separately from scalar zero distance |
| CASE-16 | dt=4/7.5/20ms, duration near integer grid/step-count overflow | ceil never shortens, k*dt timestamps, count representable | T-D/T-N | Coordinator non-RT timing math, không scheduler benchmark |
| CASE-17 | Static override25/100/>100/0 và frozen plan sau config change | O-D dilation/cap/reject; existing plan independent of mutable config | T-D/T-N | Live changes/zero override stop không suy từ static planning |
| CASE-18 | Equivalent degree↔rad scalar fixtures; ms↔s timeline | O-E conversion của q/v/a/j cùng factorπ/180; time units consistent | T-N expressed in normalized target units | Adapter/config authority chưa triển khai; no double conversion |
| CASE-19 | STOP/live override/driver switch trong callback | Static observations S05; lifecycle/failure ownership, no auto-resume claim | T-P | DEFER integration/R3 tests; không gọi return/throw là controlled stop |

## Tiêu chí để dùng kết quả sau này
Đầu tiên kiểm scalar leaf bằng bounded cases và independent oracle; sau đó mới chọn coordinator/config/RT integration scope. Source tests S08/S09 là tài sản tham khảo, không goldens đúng mặc nhiên; không regenerate hoặc copy helper duration solve làm oracle. S10 không được dùng làm PTP synchronization proof.

Đặc tả này chưa tạo test/harness hoặc sửa public API/config; validated jerk authority, nonfinite sampling policy và source provenance/license còn mở. Giữ existing Shield/E-stop/freshness semantics,8 debt cũ và PENDING_LINUX_HW; không có runtime/RT/hardware acceptance mới.
