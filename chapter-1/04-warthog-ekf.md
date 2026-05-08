# Chapter 4

## Gói warthog_ekf — Nguyên lý, Cấu trúc và Hướng dẫn sử dụng

---

### 1. Tại sao cần EKF?

Mỗi cảm biến trên xe đều có sai số và giới hạn riêng:

| Cảm biến | Cung cấp | Hạn chế |
|----------|----------|---------|
| **Encoder (odometry)** | Vận tốc vx, vy, vyaw | Drift tích lũy theo thời gian do trượt bánh |
| **IMU** | Gia tốc, vận tốc góc, hướng | Drift gyro, noise gia tốc kế |
| **GPS F9P** | Vị trí tuyệt đối lat/lon | Nhảy nhiễu từng bước (~0.5–3 m standalone), chậm (10 Hz) |

**Extended Kalman Filter (EKF)** kết hợp tất cả nguồn đo lường, cân bằng độ tin cậy của từng nguồn qua ma trận covariance, tạo ra ước lượng vị trí tốt hơn bất kỳ cảm biến đơn lẻ nào.

---

### 2. Nguyên lý EKF — Hai bước lặp

```
┌─────────────────────────────────────────────────────┐
│  PREDICT (dự đoán)                                  │
│  Dùng mô hình chuyển động (encoder + IMU):          │
│    x̂ₖ = f(x̂ₖ₋₁, uₖ)                                 │
│    Pₖ = Fₖ Pₖ₋₁ Fₖᵀ + Qₖ                            │
│  → Ước lượng trạng thái + covariance tăng lên       │
├─────────────────────────────────────────────────────┤
│  UPDATE (hiệu chỉnh)                                │
│  Khi nhận được đo lường mới (GPS, IMU, odom):       │
│    Kₖ = Pₖ Hₖᵀ (Hₖ Pₖ Hₖᵀ + Rₖ)⁻¹   (Kalman gain)   │
│    x̂ₖ = x̂ₖ + Kₖ(zₖ − Hₖ x̂ₖ)                         │
│    Pₖ = (I − Kₖ Hₖ) Pₖ                              │
│  → Covariance giảm, ước lượng tiệm cận thực tế      │
└─────────────────────────────────────────────────────┘
```

**Q (process noise)**: Tin vào mô hình ít → Q lớn → theo cảm biến nhiều hơn.  
**R (measurement noise)**: Trong `robot_localization`, R lấy từ trường `covariance` trong message của cảm biến.

---

### 3. Kiến trúc Dual EKF + navsat_transform

Gói dùng **hai EKF song song** — đây là pattern chuẩn của `robot_localization`:

```
imu/data ──────────────┬───────────────────────────────────────────┐
                       │                                           │
/warthog_velocity_     │                                           │
controller/odom ───────┤                                           │
                       ▼                                           ▼
              ┌─────────────────┐   odometry/filtered   ┌──────────────────────┐
              │  ekf_se_odom    │ ─────────────────────▶│   navsat_transform   │
              │ (world = odom)  │                       │                      │
              └─────────────────┘                       │  imu/data ──────────▶│
                      │                                 │  gps/fix  ──────────▶│
                      │ TF: odom → base_link            └──────────────────────┘
                      │                                            │
                      │                                    odometry/gps (GPS trong local frame)
                      │                                            │
                      ▼                                            ▼
              ┌──────────────────────────────────────────────────────────┐
              │               ekf_se_map   (world = map)                 │
              │               Input: odom + IMU + odometry/gps           │
              └──────────────────────────────────────────────────────────┘
                      │
                      │ odometry/filtered_map
                      │ TF: map → base_link
                      ▼
               Vị trí tuyệt đối trong map frame (dùng cho navigation)
```

**Tại sao tách làm hai EKF?**

- `ekf_odom` chạy ổn định liên tục, **không bị gián đoạn** khi GPS mất tín hiệu. Nó tạo ra `odometry/filtered` dùng làm nguồn vận tốc liên tục cho navigation stack.
- `ekf_map` cung cấp **vị trí tuyệt đối** trong map frame. Khi GPS bị khuất (tòa nhà, cây cối), `ekf_map` vẫn dự đoán được nhờ encoder + IMU, chỉ covariance tăng dần.
- `navsat_transform` làm cầu nối: chuyển GPS lat/lon → XY trong local frame, đồng bộ với datum.

---

### 4. Cấu trúc gói và các mã nguồn liên quan

```
warthog_ekf/src/
├── outdoor_waypoint_nav
|   ├── CMakeLists.txt
|   ├── package.xml
|    ├── config/
|    │   ├── ekf_se_odom.yaml      ← EKF odom-frame: encoder + IMU
|    │   ├── ekf_map.yaml       ← EKF map-frame:  encoder + IMU + GPS
|    │   └── navsat.yaml        ← navsat_transform: GPS fix → odom local
|    ├── launch/
|    │   ├── ekf_sim.launch     ← nhánh mô phỏng Gazebo
|    │   └── ekf_outdoor.launch ← nhánh outdoor thật
|    └── scripts/
|        └── sim_gps_node.py    ← GPS giả từ Gazebo ground truth
└── robot_localization
    ├── CMakeLists.txt
    ├── package.xml
     ├── params/
     ├── launch/
     ├── scripts/
     └── src/
         ├── ekf.cpp                         ← lõi math EKF: predict/correct cho 15 state
         ├── ekf_localization_node.cpp       ← `main()` chạy `RosEkf` dạng ROS node
         ├── ekf_localization_nodelet.cpp    ← bọc `RosEkf` dạng nodelet
         ├── filter_base.cpp                 ← lớp nền chung: init state, processMeasurement, control, Mahalanobis
         ├── filter_utilities.cpp            ← tiện ích chung: clamp góc, prefix frame, debug print
         ├── navsat_transform.cpp            ← chuyển GPS + IMU + odom thành odometry trong local/world frame
         ├── navsat_transform_node.cpp       ← `main()` chạy `navsat_transform` dạng ROS node
         ├── navsat_transform_nodelet.cpp    ← bọc `navsat_transform` dạng nodelet
         ├── robot_localization_estimator.cpp ← bộ đệm state và nội suy/ngoại suy theo thời gian
         ├── robot_localization_listener_node.cpp ← node service trả state/covariance theo timestamp
         ├── ros_filter.cpp                  ← lớp tích hợp ROS cho EKF/UKF: param, topic, TF, publish
         ├── ros_filter_utilities.cpp        ← tiện ích ROS/TF: lookup transform an toàn, đổi yaw/quaternion
         └── ros_robot_localization_listener.cpp ← listener dựng estimator từ output filter để truy vấn state

```
#### 4.1 `ekf.cpp`

EKF thực hiện cho state 15 chiều và control 6 chiều (..filter_common.h..)

```
[x, y, z, roll, pitch, yaw, vx, vy, vz, vroll, vpitch, vyaw, ax, ay, az]
[vx, vy, vz, vroll, vpitch, vyaw]
```
Điểm quan trọng là `ekf.cpp` không tự điều phối vòng lặp. Luồng thật bắt đầu ở ..FilterBase::processMeasurement().. trong `filter_base.cpp`. Measurement đi vào mang theo ..measurement_.., ..covariance_.., ..updateVector_.., ..mahalanobisThresh_.., ..time_.. (..filter_base.h..).

1. Nếu filter chưa khởi tạo, ..processMeasurement().. copy trực tiếp các phần tử được bật trong ..updateVector_.. từ measurement vào ..state_.., đồng thời copy covariance tương ứng vào ..estimateErrorCovariance_.., rồi đặt ..initialized_ = true...
2. Nếu đã khởi tạo, nó tính ..delta = measurement.time_ - lastMeasurementTime_.. (`filter_base.cpp`). Nếu ..delta > 0.. thì:
- ..validateDelta(delta)..
- gọi ..predict(measurement.time_, delta)..
- lưu ..predictedState_..
- rồi gọi ..correct(measurement)..
3. Cuối vòng, nó cập nhật ..lastMeasurementTime_.. nếu timestamp không lùi.

Tức là chu kỳ thực tế là:
```
Measurement -> processMeasurement() -> predict() -> correct()
```

**Predict** trong ekf.cpp

..predict().. làm 5 việc chính.

1. Bóc state hiện tại ra thành các biến dễ dùng: roll, pitch, yaw, vx, vy, vz, vpitch, vyaw, ax, ay, az.
2. Tính sin/cos của roll-pitch-yaw. Đây là dấu hiệu mô hình dự đoán là phi tuyến.
3. Gọi ..prepareControl(referenceTime, delta)... Hàm này 
- kiểm tra control có bị timeout không
- với từng trục control được bật, chuyển “velocity command” thành “acceleration command”
- dùng ..computeControlAcceleration().. để áp gain và kẹp theo accel/decel limit (..filter_base.h..) 
4. Xây ..transferFunction_.., ma trận này là mô hình động học rời rạc:
- x, y, z được cập nhật từ vx, vy, vz sau khi quay theo roll/pitch/yaw
- x, y, z nhận thêm 0.5 * a * dt^2
- roll, pitch, yaw được cập nhật từ vroll, vpitch, vyaw
- vx, vy, vz được cập nhật từ ax, ay, az
5. Vì mô hình này phi tuyến theo góc, code tính Jacobian ..transferFunctionJacobian_.. là phần “extended” của EKF: cập nhật state dùng mô hình phi tuyến ..f(x).., còn cập nhật covariance dùng Jacobian ..J = ∂f/∂x...
Sau đó là bước áp control thực tế :
- ..Vroll.., ..Vpitch.., ..Vyaw.. được cộng trực tiếp bởi ..controlAcceleration * dt..
- ..Ax.., ..Ay.., ..Az.. được gán từ ..controlAcceleration.. nếu trục đó có control
Chi tiết này khá quan trọng: model không có angular acceleration state, nên trục quay phải cộng trực tiếp vào angular velocity; còn trục tịnh tiến thì đã có ax, ay, az trong state nên chỉ cần cập nhật acceleration state, rồi phép nhân ma trận sẽ tự tích phân ra velocity và position.
Cuối predict:
- ..state_ = transferFunction_ * state_..
- wrap roll/pitch/yaw về [-pi, pi] 
- cập nhật covariance theo:
..P = J P J^T + dt * Q..
Nếu bật ..useDynamicProcessNoiseCovariance_.., thì ..Q.. được scale theo norm của vector vận tốc hiện tại ở `ekf.cpp` (line 352) và `filter_base.cpp` (line 136). Nghĩa là robot đứng yên sẽ không tự phồng pose covariance quá mạnh.

**Correct** trong ekf.cpp
..correct().. bắt đầu không fuse toàn bộ 15 state. Nó duyệt ..measurement.updateVector_.. và chỉ lấy các phần tử
- được bật
- không phải NaN
- không phải Inf

Từ danh sách index đó, nó dựng các ma trận con
- ..stateSubset..: phần state đang được đo
- ..measurementSubset..: vector đo
- ..measurementCovarianceSubset..: covariance đo ..R..
- ..stateToMeasurementSubset..: ma trận ..H..
- ..kalmanGainSubset..: gain ..K..
- ..innovationSubset = z - Hx..

>Điểm đáng chú ý: ..H.. ở đây chỉ là ma trận chọn phần tử, tức đặt 1 vào đúng cột state cần cập nhật. Nói cách khác, measurement model ở đây là “đo trực tiếp state”, không phải một hàm đo phi tuyến phức tạp. Phần phi tuyến của EKF nằm ở ..predict().., không nằm ở ..correct()...

Trước khi dùng R, code xử lý 2 trường hợp dữ liệu xấu 
- diagonal covariance âm thì lấy trị tuyệt đối
- variance quá nhỏ < 1e-9 thì nâng lên 1e-9 để tránh nổ số khi nghịch đảo

Sau đó nó tính Kalman gain:
..K = P H^T (H P H^T + R)^-1..
Tiếp theo:
- ..innovation = measurementSubset - stateSubset.. 
- nếu innovation thuộc roll/pitch/yaw thì wrap về [-pi, pi] 

Bước wrap innovation góc là cực quan trọng. Ví dụ state đang 179°, measurement là -179°, sai số thực tế phải là 2°, không phải -358°.
Trước khi update, nó chạy cổng Mahalanobis. Nếu measurement lệch quá xa dự đoán so với uncertainty hiện có, update đó bị bỏ.

Nếu pass Mahalanobis:
- update state:
..x = x + K * innovation..
- update covariance theo Joseph form:
..(I - KH) P (I - KH)^T + K R K^T..
- wrap lại các góc

Joseph form được dùng vì ổn định số tốt hơn so với viết rút gọn kiểu ..(I - KH)P...

>Nếu nhìn theo đúng “luồng hoạt động”, file này chia làm 3 lớp:
>- ..FilterBase::processMeasurement().. quyết định lúc nào predict, lúc nào correct
>- ..Ekf::predict().. mô hình hóa chuyển động phi tuyến 15 state và linearize bằng Jacobian
>- ..Ekf::correct().. lấy measurement đã được map vào state-space, chọn đúng subset cần fuse, loại outlier bằng Mahalanobis, rồi update state/covariance

#### 4.2 `ekf_localization_node.cpp`
`ekf_localization_node.cpp` là file ..main().. để biến EKF của ..robot_localization.. thành một ROS node chạy độc lập. Nó không chứa thuật toán EKF; nó chỉ khởi động và giao việc cho lớp wrapper ROS. 
1. ..ros::init(argc, argv, "ekf_navigation_node").. đăng ký process này thành ROS node, với tên mặc định là ..ekf_navigation_node...
2. Tạo 2 ..NodeHandle..:
nh cho namespace thường
..nh_priv("~").. cho private params của node
3. Tạo đối tượng ..RobotLocalization::RosEkf ekf(nh, nh_priv)...
..RosEkf.. thực ra chỉ là alias của ..RosFilter<Ekf>... Nghĩa là:
..Ekf.. là engine filter toán học
..RosFilter<>.. là lớp bọc ROS: topic, TF, param, timer, service, publish
4. Gọi ..ekf.initialize().. 
nạp params, frame, debug, diagnostics trong ..loadParams()..
advertise ..odometry/filtered.. và optional ..accel/filtered.., rồi tạo timer update định kỳ
tạo service ..set_pose.., ..enable.., ..toggle.. 
đăng ký subscriber cho các sensor cấu hình như ..odom0.., rồi tương tự cho ..pose/twist/imu.. ở các đoạn sau
5. ..ros::spin().. giữ node sống và chờ callbacks/timer 

#### 4.3 `ekf_localization_nodelet.cpp`

`ekf_localization_nodelet.cpp` có cùng nhiệm vụ với `ekf_localization_node.cpp`, nhưng thay vì chạy như một process ROS độc lập, nó đóng gói EKF dưới dạng **nodelet** để được load vào một ..nodelet manager...

1. File này không có ..main()... Thay vào đó, nó khai báo ..class EkfNodelet : public nodelet::Nodelet...
2. Trong `onInit()`, nodelet lấy:
- ..getNodeHandle().. cho namespace thường
- ..getPrivateNodeHandle().. cho private params
3. Sau đó nó tạo ..std::unique_ptr&lt;RosEkf&gt;.. rồi gọi ..initialize().. giống bản node thường.
4. Cuối file, ..PLUGINLIB_EXPORT_CLASS(…).. đăng ký class này với ..pluginlib.., để ..nodelet manager.. có thể load động nodelet vào runtime.

**Ý nghĩa thực tế**

- Bản ..node..: dễ chạy riêng bằng ..rosrun.. hoặc ..roslaunch.., mỗi node là một process độc lập.
- Bản ..nodelet..: nhiều thành phần có thể chạy chung một process, giúp giảm serialize/copy message giữa các node tốc độ cao.
- Toán EKF bên trong **không đổi**; khác biệt chủ yếu là cách ROS khởi tạo và vận hành wrapper đó.

>Nói ngắn gọn: `ekf_localization_node.cpp` là cửa vào dạng executable, còn `ekf_localization_nodelet.cpp` là cửa vào dạng plugin nodelet. Cả hai đều chỉ “bootstrap” ..RosEkf..; toán EKF thật vẫn nằm ở `ekf.cpp`, còn lớp tích hợp với ROS nằm ở `ros_filter.cpp`.

#### 4.4 `filter_base.cpp`

`filter_base.cpp` là **xương sống chung** cho cả EKF và UKF. Nó không chứa mô hình chuyển động cụ thể, nhưng nó giữ toàn bộ state, covariance, control, timestamp, và đặc biệt là điều phối chu kỳ:

```text
measurement đến -> processMeasurement()
                  -> nếu cần thì predict()
                  -> correct()
                  -> cập nhật timestamp
```

Nói cách khác:

- `ekf.cpp` trả lời câu hỏi: “dự đoán và hiệu chỉnh theo công thức EKF như thế nào?”
- `filter_base.cpp` trả lời câu hỏi: “khi nào gọi predict, khi nào gọi correct, dữ liệu nào được giữ lại giữa các vòng?”

**Các dữ liệu lõi mà ..FilterBase.. nắm**

- ..state_..: vector trạng thái hiện tại của bộ lọc.
- ..predictedState_..: trạng thái ngay sau predict, trước correct.
- ..estimateErrorCovariance_..: ma trận covariance của ước lượng hiện tại.
- ..processNoiseCovariance_..: nhiễu mô hình tĩnh ..Q...
- ..dynamicProcessNoiseCovariance_..: ..Q.. động, được scale theo vận tốc nếu bật tính năng đó.
- ..transferFunction_.., ..transferFunctionJacobian_..: để lớp con (..Ekf.., ..Ukf..) dùng trong bước predict.
- ..latestControl_.., ..controlAcceleration_..: command điều khiển gần nhất và gia tốc suy ra từ command đó.
- ..lastMeasurementTime_.., ..latestControlTime_..: mốc thời gian để tính ..delta...
- ..initialized_..: cờ cho biết filter đã nhận measurement đầu tiên hay chưa.

**4.4.1 Constructor và ..reset()..**

Khi ..FilterBase.. được tạo, constructor gọi ngay ..reset()... Đây là bước dọn toàn bộ bộ lọc về trạng thái ban đầu:

- ..initialized_ = false..
- ..state_ = 0..
- ..predictedState_ = 0..
- ..controlAcceleration_ = 0..
- ..transferFunction_ = I..
- ..transferFunctionJacobian_ = 0..
- ..identity_ = I..
- nạp giá trị mặc định cho ..processNoiseCovariance_..

Ý nghĩa của ..reset().. là: từ góc nhìn runtime, bộ lọc quay về trạng thái “chưa biết gì về robot”.

>Về mặt vận hành, filter khởi tạo ..estimateErrorCovariance_ = I * 1e-7... Khi measurement đầu tiên đến, các thành phần được bật trong ..updateVector_.. sẽ được gán lại covariance từ chính measurement đó. Vì vậy, measurement đầu tiên thực chất thiết lập mức bất định ban đầu cho các biến được fuse.

**4.4.2 ..processMeasurement().. là entry point quan trọng nhất**

Đây là hàm trung tâm của ..FilterBase... Mọi measurement sau khi được `ros_filter.cpp` chuẩn hóa thành ..Measurement.. đều đi vào đây.

Luồng của ..processMeasurement().. có 2 nhánh lớn:

**Nhánh A: Filter chưa khởi tạo**

Nếu ..initialized_ == false.., filter chưa chạy predict/correct gì cả. Khi đó:

1. Duyệt ..measurement.updateVector_..
2. Chỉ copy những state nào được phép fuse từ ..measurement.measurement_.. sang ..state_..
3. Copy covariance tương ứng từ ..measurement.covariance_.. sang ..estimateErrorCovariance_..
4. Đặt ..initialized_ = true..

Đây là bước “đặt mốc ban đầu” cho filter. Measurement đầu tiên không đi qua công thức EKF đầy đủ; nó chỉ dùng để khởi tạo trạng thái.

**Nhánh B: Filter đã khởi tạo**

Nếu ..initialized_ == true.., hàm sẽ chạy chu trình chuẩn:

1. Tính:

```text
delta = measurement.time_ - lastMeasurementTime_
```

2. Nếu ..delta > 0..:
- gọi ..validateDelta(delta).. để chặn trường hợp thời gian ROS nhảy quá lớn, ví dụ replay bag với ..use_sim_time..
- gọi ..predict(measurement.time_, delta)..
- lưu kết quả predict vào ..predictedState_..

3. Sau predict, luôn gọi:

```text
correct(measurement)
```

4. Cuối cùng, nếu ..delta >= 0.., cập nhật:

```text
lastMeasurementTime_ = measurement.time_
```

Nhìn theo đúng luồng chạy:

```text
measurement
  -> processMeasurement()
      -> nếu là measurement đầu tiên: khởi tạo state
      -> nếu không:
           -> tính delta
           -> predict()
           -> predictedState_ = state_
           -> correct()
      -> cập nhật lastMeasurementTime_
```

**4.4.3 Vì sao ..FilterBase.. quan trọng hơn vẻ ngoài của nó**

Nếu chỉ nhìn `ekf.cpp`, dễ tưởng vòng lặp EKF là do `ekf.cpp` điều khiển. Thực ra không phải. `ekf.cpp` chỉ cài đặt:

- ..predict()..
- ..correct()..

Còn việc **measurement nào đi trước**, **có predict hay không**, **lần đầu thì khởi tạo kiểu gì**, **timestamp nào được lưu lại** là do ..FilterBase::processMeasurement().. quyết định.

Vì thế, muốn hiểu “EKF trong robot_localization chạy như thế nào”, bắt buộc phải hiểu ..FilterBase.. trước.

**4.4.4 Phần control: từ command vận tốc sang gia tốc dùng cho predict**

..FilterBase.. còn giữ logic xử lý control input qua ..setControl().., ..setControlParams().. và ..prepareControl()...

Luồng của phần này là:

1. `ros_filter.cpp` nhận ..cmd_vel.. rồi gọi ..setControl(...)..
2. ..latestControl_.. và ..latestControlTime_.. được lưu lại
3. Khi predict bắt đầu, `ekf.cpp` gọi ..prepareControl(referenceTime, delta)..
4. ..prepareControl().. sẽ:
- reset ..controlAcceleration_.. về 0
- kiểm tra control có bị timeout không
- với từng trục được bật trong ..controlUpdateVector_.., gọi ..computeControlAcceleration()...

..computeControlAcceleration()... không đưantrol vào state một cách thô bạo. Nó làm 3 việc:

- tính sai số giữa command và state hiện tại
- phân biệt đang tăng tốc hay giảm tốc
- kẹp giá trị gia tốc theo ..accelerationLimit.. hoặc ..decelerationLimit..

Tức là command ..vx.. không được coi là “vận tốc đúng ngay lập tức”, mà được đổi thành một gia tốc hợp lý để predict dùng dần theo thời gian.

**4.4.5 Dynamic process noise covariance**

Nếu bật ..useDynamicProcessNoiseCovariance_.., ..FilterBase.. sẽ không dùng ..Q.. cố định hoàn toàn.

Thay vào đó, ..computeDynamicProcessNoiseCovariance().. lấy norm của vector vận tốc hiện tại, dựng một ma trận đường chéo, rồi scale phần nhiễu process liên quan đến pose. Ý tưởng là:

- robot đứng yên -> pose không nên tự tăng uncertainty quá mạnh
- robot chạy nhanh -> pose uncertainty có thể tăng nhanh hơn

Đây là một cơ chế thực dụng để làm cho covariance phản ánh hành vi chuyển động tốt hơn.

**4.4.6 Các helper an toàn trong runtime**

..FilterBase.. có 3 helper rất quan trọng:

- ..validateDelta(delta)..: nếu ..delta.. quá lớn bất thường thì ép về ..0.01.., tránh nổ filter khi thời gian ROS bị nhảy.
- ..wrapStateAngles()..: ép ..roll.., ..pitch.., ..yaw.. về khoảng ..[-pi, pi]...
- ..checkMahalanobisThreshold(...)..: kiểm tra innovation có quá xa dự đoán không; nếu quá ngưỡng thì reject measurement đó.

Ba hàm này không phải “toán EKF lõi”, nhưng lại cực quan trọng cho tính ổn định khi chạy ngoài đời thật.

>**Cách hiểu ngắn gọn**
>
>`filter_base.cpp` không phải là nơi viết công thức EKF, nhưng nó là nơi quyết định **nhịp tim** của bộ lọc. Nếu `ekf.cpp` là “bộ não tính toán”, thì `filter_base.cpp` là phần giữ trạng thái, đồng hồ thời gian, command control và luật chơi của toàn bộ predict/correct cycle.

#### 4.5 `filter_utilities.cpp`

`filter_utilities.cpp` là file helper nhỏ, không trực tiếp chạy EKF hay mở ROS node, nhưng lại được nhiều file khác gọi tới để tránh lặp code.

Nó chủ yếu làm 3 việc:

1. Overload toán tử in cho ..Eigen::MatrixXd.., ..Eigen::VectorXd.. và một vài ..std::vector.. để log debug dễ đọc hơn.
2. Cung cấp ..FilterUtilities::appendPrefix().. để nối ..tf_prefix.. vào ..frame_id.. theo cách an toàn với ..tf2...
3. Cung cấp ..FilterUtilities::clampRotation().. để ép góc về dải chuẩn ..[-pi, pi].. bằng ..angles::normalize_angle()...

Ý nghĩa thực tế của file này là: những việc “nhỏ nhưng lặp đi lặp lại” như chuẩn hóa tên frame hay chặn góc vượt quá ..pi.. không bị rải khắp codebase, mà được gom về một chỗ.

>Nói ngắn gọn: `filter_utilities.cpp` là hộp đồ nghề nền của ..robot_localization..; không làm lọc trạng thái, nhưng giúp các file lõi viết gọn và an toàn hơn.

#### 4.6 `navsat_transform.cpp`

`navsat_transform.cpp` là file cực quan trọng khi muốn đưa GPS vào pipeline EKF của ..robot_localization...

**Bài toán mà file này giải**

GPS đưa ra dữ liệu địa lý kiểu:

- ..latitude..
- ..longitude..
- ..altitude..

Trong khi EKF lại muốn measurement ở dạng tọa độ Descartes trong một frame cục bộ như:

- ..map..
- ..odom..

Ngoài ra, GPS chỉ cho ta vị trí, chứ không cho biết robot đang quay theo hướng nào một cách phù hợp với world frame của EKF. Vì vậy cần thêm:

- ..imu/data.. để lấy heading
- ..odometry/filtered.. để biết robot đang ở đâu trong world frame hiện tại

Nhiệm vụ của `navsat_transform.cpp` là:

1. tạo quan hệ giữa **GPS world** và **world frame của EKF**
2. đổi từng bản tin ..gps/fix.. thành ..odometry/gps..
3. nếu cần, đổi ngược pose đã filter từ ..odometry/filtered.. về ..gps/filtered..

**Input và output chính**

- Subscribe:
  - ..odometry/filtered..
  - ..gps/fix..
  - ..imu/data.. nếu không dùng ..use_odometry_yaw.. và không dùng manual datum
- Publish:
  - ..odometry/gps..
  - optional ..gps/filtered..
- Service:
  - ..datum..
  - ..toLL..
  - ..fromLL..
  - ..setUTMZone..

**4.6.1 Constructor: nạp tham số và dựng khung chạy**

Constructor của ..NavSatTransform.. làm các việc sau:

1. Chờ ROS time hợp lệ bằng ..ros::Time::waitForValid()...
2. Nạp các param quan trọng như:
   - ..magnetic_declination_radians..
   - ..yaw_offset..
   - ..broadcast_cartesian_transform..
   - ..zero_altitude..
   - ..publish_filtered_gps..
   - ..use_odometry_yaw..
   - ..wait_for_datum..
   - ..use_local_cartesian..
3. Tạo các service và subscriber.
4. Nếu user cấu hình sẵn ..datum.. thì gọi ..datumCallback().. để tự seed hệ quy chiếu ngay từ đầu.
5. Tạo timer gọi ..periodicUpdate().. theo tần số cấu hình.

Ngay từ constructor, file này cũng chuẩn bị một loạt cờ trạng thái:

- ..has_transform_gps_..
- ..has_transform_odom_..
- ..has_transform_imu_..
- ..transform_good_..
- ..gps_updated_..
- ..odom_updated_..

Các cờ này là chìa khóa để hiểu logic file: node chỉ bắt đầu publish ổn định khi nó đã có đủ thông tin để nói rằng:

>“Tôi đã biết GPS đang nằm ở đâu trong hệ tọa độ địa lý, robot đang nằm ở đâu trong world frame cục bộ, và robot đang quay theo hướng nào.”

**4.6.2 Ý tưởng lõi: dựng transform giữa GPS world và world frame của EKF**

Muốn fuse GPS, ..navsat_transform.. phải tìm được một rigid transform giữa:

- ..cartesian_frame..: UTM hoặc local ENU
- ..world_frame..: thường là ..map.. hoặc ..odom..

Luồng dựng transform này diễn ra theo 3 nguồn dữ liệu đầu tiên:

```text
gps/fix            -> vị trí địa lý đầu tiên của robot
imu/data           -> heading đầu tiên của robot
odometry/filtered  -> pose đầu tiên của robot trong world frame

3 nguồn này
  -> computeTransform()
  -> tạo world_frame <-> cartesian_frame
```

Nói đơn giản hơn:

- GPS cho biết robot ở đâu trên Trái Đất
- IMU cho biết robot đang quay hướng nào
- odometry cho biết robot đang ở đâu trong hệ tọa độ cục bộ mà EKF đang dùng

Khi ghép 3 mảnh đó lại, node suy ra được phép đổi qua đổi lại giữa hai thế giới:

- thế giới địa lý của GPS
- thế giới cục bộ của EKF

**4.6.3 Bước đầu tiên: nhận GPS đầu tiên qua ..setTransformGps()..**

Khi ..gpsFixCallback().. nhận được một GPS fix tốt:

1. kiểm tra fix có hợp lệ không
2. nếu chưa có transform và không dùng manual datum, gọi ..setTransformGps(msg)..
3. đổi ..latitude/longitude/altitude.. sang tọa độ Descartes:
   - UTM nếu ..use_local_cartesian_ == false..
   - local ENU nếu ..use_local_cartesian_ == true..
4. lưu kết quả vào ..transform_cartesian_pose_..

Đây chính là mốc “GPS nói robot đang ở vị trí nào trong thế giới địa lý”.

Trong bước này, code cũng tính thêm:

- ..utm_zone_..
- ..northp_..
- ..utm_meridian_convergence_..

..utm_meridian_convergence_.. rất quan trọng vì lưới UTM không trùng hoàn toàn với trục East/North thật. Nếu bỏ qua thành phần này, heading ghép giữa GPS và IMU có thể bị lệch.

**4.6.4 Bước thứ hai: nhận odometry đầu tiên qua ..setTransformOdometry()..**

Khi ..odomCallback().. nhận được ..odometry/filtered..:

1. lưu:
   - ..world_frame_id_ = msg->header.frame_id..
   - ..base_link_frame_id_ = msg->child_frame_id..
2. nếu chưa có transform và không dùng manual datum, gọi ..setTransformOdometry(msg)..
3. lưu pose odom đầu tiên vào ..transform_world_pose_..

Đây là mốc “robot đang ở đâu trong world frame của EKF”.

Nếu bật ..use_odometry_yaw.., code còn lấy luôn orientation từ odometry để giả lập một bản tin IMU và đẩy qua ..imuCallback()... Nghĩa là heading dùng cho việc dựng GPS transform có thể lấy từ EKF/odom thay vì từ IMU vật lý.

**4.6.5 Bước thứ ba: nhận heading qua ..imuCallback()..**

Khi có IMU:

1. lấy quaternion orientation từ IMU
2. lookup transform từ frame IMU về ..base_link..
3. loại bỏ offset lắp đặt IMU so với thân robot
4. xử lý trường hợp IMU gắn lệch trục, ví dụ quay ngang 90 độ
5. lưu orientation đã hiệu chỉnh vào ..transform_orientation_..
6. đặt ..has_transform_imu_ = true..

Điểm rất dễ bỏ sót là:

- IMU không nhất thiết được gắn thẳng hàng với ..base_link..
- vì vậy không thể lấy yaw thô từ IMU rồi dùng ngay

File này sửa đúng chuyện đó trước khi dựng global transform.

**4.6.6 Trái tim của file: ..computeTransform()..**

Khi đã có đủ:

- ..has_transform_gps_ == true..
- ..has_transform_odom_ == true..
- ..has_transform_imu_ == true..

thì ..computeTransform().. mới bắt đầu chạy thật.

Luồng của nó là:

1. Lấy pose GPS trong hệ Cartesian.
   Nếu GPS antenna không nằm đúng tại ..base_link.., gọi ..getRobotOriginCartesianPose().. để đổi từ vị trí antenna sang vị trí gốc robot.
2. Lấy yaw từ IMU.
3. Hiệu chỉnh yaw bằng:
   - ..magnetic_declination_..
   - ..yaw_offset_..
   - ..utm_meridian_convergence_..
4. Bỏ roll và pitch khỏi pose world ban đầu của odometry, chỉ giữ yaw.
5. Dựng một transform sao cho:

```text
cartesian pose hiện tại của robot
  + heading hiện tại
==>
world pose hiện tại của robot
```

6. Lưu transform đó vào:
   - ..cartesian_world_transform_..
   - ..cartesian_world_trans_inverse_..
7. Đặt ..transform_good_ = true..

Hiểu bằng lời đơn giản:

>..computeTransform().. đang trả lời câu hỏi: “Nếu robot đang đứng ở điểm GPS này và đang quay theo yaw này, thì điểm đó tương ứng với đâu trong frame ..map/odom.. mà EKF đang dùng?”

Sau khi biết câu trả lời này một lần, mọi GPS fix sau đó đều có thể được đổi sang world frame của EKF.

**4.6.7 Runtime bình thường: đổi ..gps/fix.. thành ..odometry/gps..**

Sau khi ..transform_good_.. đã đúng, timer ..periodicUpdate().. không còn lo khởi tạo nữa. Nó chuyển sang publish dữ liệu.

Luồng của nhánh GPS là:

1. ..gpsFixCallback().. nhận GPS mới
2. đổi lat/lon sang UTM hoặc local ENU
3. lưu vào ..latest_cartesian_pose_.. và ..latest_cartesian_covariance_..
4. đặt ..gps_updated_ = true..
5. timer gọi ..prepareGpsOdometry()..

Trong ..prepareGpsOdometry()..:

1. lấy ..latest_cartesian_pose_..
2. gọi ..cartesianToMap().. để đưa điểm GPS từ hệ Cartesian sang ..world_frame..
3. gọi ..getRobotOriginWorldPose().. để bỏ offset của GPS antenna, lấy pose của chính robot chứ không phải pose của cảm biến GPS
4. quay covariance GPS sang world frame
5. điền vào message ..nav_msgs::Odometry..
6. publish ra ..odometry/gps..

Đây chính là output mà EKF global thường dùng để fuse GPS.

**4.6.8 Runtime ngược chiều: đổi ..odometry/filtered.. thành ..gps/filtered..**

Nếu bật ..publish_filtered_gps.., node còn làm chiều ngược lại.

Luồng này nằm ở ..prepareFilteredGps()..:

1. lấy pose filter mới nhất trong ..latest_world_pose_..
2. gọi ..mapToLL().. để đổi ngược từ world frame về lat/lon
3. quay covariance từ world frame về GPS frame
4. publish thành ..gps/filtered..

Output này hữu ích khi muốn xem robot hiện đang được EKF ước lượng ở đâu trên bản đồ địa lý thật.

**4.6.9 Vì sao file này phải xử lý offset cảm biến GPS**

Trên robot thật, GPS thường không nằm đúng ở gốc ..base_link... Ví dụ antenna nằm phía trước hoặc phía trên thân robot.

Nếu không xử lý offset:

- pose GPS sẽ là pose của antenna
- nhưng EKF lại đang ước lượng pose của robot tại ..base_link..

Sai lệch này đặc biệt rõ khi robot quay vòng hoặc khi GPS đặt xa tâm quay.

Vì vậy file có hai helper riêng:

- ..getRobotOriginCartesianPose()..: sửa offset ở phía Cartesian/GPS
- ..getRobotOriginWorldPose()..: sửa offset ở phía world frame

Nhờ đó, ..odometry/gps.. trở thành measurement của **gốc robot**, không phải measurement của cảm biến GPS.

**4.6.10 Các service hỗ trợ**

- ..datumCallback()..: cho phép user tự chỉ định datum thay vì chờ GPS đầu tiên.
- ..toLLCallback()..: đổi điểm trong world frame sang lat/lon.
- ..fromLLCallback()..: đổi lat/lon sang point trong world frame.
- ..setUTMZoneCallback()..: ép dùng UTM zone do user chọn.

Các service này không trực tiếp làm EKF tốt hơn, nhưng cực tiện khi debug map, waypoint, hoặc muốn neo hệ tọa độ vào một datum cố định.

**4.6.11 Cách hiểu đúng vai trò của file này**

Điểm dễ nhầm là tưởng `navsat_transform.cpp` cũng là một bộ lọc như EKF. Thực ra không phải.

File này:

- **không** ước lượng state
- **không** làm predict/correct
- **không** fusion sensor theo nghĩa thống kê

Nó chỉ làm một việc rất quan trọng:

>đưa dữ liệu GPS từ thế giới địa lý sang đúng hệ tọa độ mà EKF hiểu được, và nếu cần thì đổi ngược lại.

>**Cách hiểu ngắn gọn**
>
>`navsat_transform.cpp` là “bộ phiên dịch tọa độ” giữa GPS và EKF. Nó dùng GPS để biết vị trí địa lý, IMU để biết heading, odometry để biết robot đang ở đâu trong frame cục bộ, rồi dựng transform giữa hai thế giới đó. Khi transform đã tốt, mỗi bản tin ..gps/fix.. sẽ được đổi thành ..odometry/gps.. để EKF global fuse được như một measurement bình thường.

#### 4.7 `navsat_transform_node.cpp`

`navsat_transform_node.cpp` là file ..main().. của ..navsat_transform...

Luồng của nó rất ngắn:

1. ..ros::init(..., "navsat_transform_node")..
2. tạo ..ros::NodeHandle nh.. và ..ros::NodeHandle nh_priv("~")..
3. tạo đối tượng ..RobotLocalization::NavSatTransform trans(nh, nh_priv)..
4. gọi ..ros::spin()..

Nó không chứa logic GPS hay phép đổi tọa độ; toàn bộ phần đó nằm trong `navsat_transform.cpp`.

#### 4.8 `navsat_transform_nodelet.cpp`

`navsat_transform_nodelet.cpp` là bản nodelet của ..navsat_transform...

Nó làm đúng vai trò tương tự `navsat_transform_node.cpp`, chỉ khác cách ROS khởi tạo:

1. khai báo ..class NavSatTransformNodelet : public nodelet::Nodelet..
2. trong ..onInit().. lấy ..getNodeHandle().. và ..getPrivateNodeHandle()..
3. tạo ..std::unique_ptr&lt;NavSatTransform&gt;..
4. export class bằng ..PLUGINLIB_EXPORT_CLASS(...)..

Ý nghĩa:

- bản ..node..: chạy như process riêng
- bản ..nodelet..: được load bởi ..nodelet manager.. để giảm copy message

Phần đổi GPS sang odom hoàn toàn không đổi; chỉ khác lớp vỏ ROS.

#### 4.9 `robot_localization_estimator.cpp`

`robot_localization_estimator.cpp` là một bộ ước lượng phụ dùng để **truy vấn lại state theo thời gian**, chứ không phải node EKF chính đang chạy publish trên mạng ROS.

**Vai trò của file này**

Nó giữ một buffer các state đã biết:

- vector trạng thái
- covariance
- timestamp

rồi trả lời câu hỏi kiểu:

>“Tại thời điểm ..t.., state của robot là gì?”

**4.9.1 Buffer trạng thái**

File này dùng ..boost::circular_buffer&lt;EstimatorState&gt;.. làm bộ nhớ vòng.

Mỗi ..EstimatorState.. chứa:

- ..time_stamp..
- ..state..
- ..covariance..

..setState().. sẽ chèn state mới vào buffer theo đúng thứ tự thời gian:

- nếu mới hơn tất cả -> push cuối
- nếu cũ hơn một số phần tử -> chèn vào đúng vị trí

Như vậy buffer luôn giữ states theo thứ tự thời gian, kể cả khi message đến hơi lệch thứ tự.

**4.9.2 Hỏi state tại một thời điểm qua ..getState()..**

Khi ai đó gọi ..getState(time, state).., file này làm:

1. nếu buffer rỗng -> trả lỗi
2. tìm state gần nhất trước thời điểm hỏi
3. tìm state gần nhất sau thời điểm hỏi
4. rơi vào một trong 4 trường hợp:
   - có đúng timestamp -> trả luôn
   - có cả trước và sau -> đi vào nhánh ..Interpolation..
   - chỉ có state trước -> extrapolate ra tương lai
   - chỉ có state sau -> extrapolate ngược về quá khứ

Điểm cần hiểu chính xác là: nhánh tên là ..interpolate().. nhưng implementation hiện tại vẫn gọi ..extrapolate().. từ state trước đó. Tức là về hành vi runtime, file này chưa nội suy “hai phía” thật sự; nó đang lấy state trước rồi predict tới thời điểm cần hỏi.

**4.9.3 ..extrapolate().. dùng lại EKF/UKF như một máy predict**

Đây là phần hay của file:

1. lấy một state biên ..boundary_state..
2. nạp lại state và covariance đó vào một filter nội bộ
3. tính:

```text
delta = requested_time - boundary_state.time_stamp
```

4. gọi ..filter_->predict(boundary_state.time_stamp, delta)..
5. lấy ra state và covariance mới

Tức là file này tái sử dụng luôn mô hình chuyển động của EKF/UKF để “suy ra state ở thời điểm cần hỏi”.

**4.9.4 Vì sao cần file này**

Nếu chỉ giữ mỗi state mới nhất, ta chỉ trả lời được:

- robot đang ở đâu **ngay bây giờ**

Nhưng nhiều bài toán debug, replay, đồng bộ sensor, hoặc service query lại cần:

- robot ở đâu lúc ..t = 123.45.. giây

`robot_localization_estimator.cpp` chính là lớp đệm giải quyết bài toán đó.

>Nói ngắn gọn: `robot_localization_estimator.cpp` là bộ nhớ có khả năng “ước lượng lại state theo timestamp”. Nó không subscribe hay publish gì cả; nó chỉ giữ lịch sử state và dùng EKF/UKF nội bộ để suy ra state tại thời điểm được yêu cầu.

#### 4.10 `robot_localization_listener_node.cpp`

`robot_localization_listener_node.cpp` là một service node bọc quanh ..RosRobotLocalizationListener...

Luồng của nó:

1. tạo service ..get_state..
2. khi có request, gọi ..rll_.getState(...)..
3. copy ..Eigen::VectorXd.. và ..Eigen::MatrixXd.. sang mảng trong response
4. chạy ..ros::spin()..

Nó không tính toán localization; nó chỉ biến khả năng “truy vấn state theo thời gian” thành một ROS service dùng được từ ngoài.

#### 4.11 `ros_filter.cpp` (Phần 1: Bộ điều phối ROS và vòng lặp chính)

`ros_filter.cpp` là file lớn nhất và cũng là file quan trọng nhất về mặt **vận hành hệ thống**.

Nếu:

- `ekf.cpp` là nơi viết toán EKF
- `filter_base.cpp` là nơi giữ state và điều phối predict/correct ở mức thuật toán

thì `ros_filter.cpp` là lớp đứng ở giữa ROS và filter toán học, chịu trách nhiệm:

- đọc param
- mở subscriber/publisher/service
- đổi ROS message thành measurement nội bộ
- xếp measurement theo thời gian
- gọi filter đúng nhịp
- publish kết quả ra topic và TF

Có thể xem nó như “trạm điều độ trung tâm” của ..robot_localization...

**Luồng tổng thể của file**

```text
sensor ROS messages
  -> callback tương ứng
  -> preparePose / prepareTwist / prepareAcceleration
  -> enqueueMeasurement()
  -> measurementQueue_
  -> periodicUpdate()
  -> integrateMeasurements()
  -> filter_.processMeasurement()
  -> publish odometry/filtered + TF + accel/filtered
```

**4.11.1 Constructor và ..initialize()..**

Constructor của ..RosFilter&lt;T&gt;.. chủ yếu đặt giá trị mặc định:

- frame mặc định: ..map.., ..odom.., ..base_link..
- cờ như ..publishTransform_.., ..twoDMode_.., ..useControl_..
- danh sách tên state để dùng cho diagnostics

Sau đó ..initialize().. mới thật sự khởi động node:

1. gọi ..loadParams()..
2. đăng ký diagnostic updater
3. advertise ..odometry/filtered..
4. nếu cần thì advertise ..accel/filtered..
5. tạo timer gọi ..periodicUpdate()..

**4.11.2 ..loadParams().. là nơi đọc gần như toàn bộ launch/yaml**

..loadParams().. rất dài vì nó phải đọc gần như toàn bộ cấu hình của node:

- frame:
  - ..map_frame..
  - ..odom_frame..
  - ..base_link_frame..
  - ..base_link_frame_output..
  - ..world_frame..
- tần số và timeout:
  - ..frequency..
  - ..sensor_timeout..
  - ..transform_timeout..
  - ..transform_time_offset..
- mode:
  - ..two_d_mode..
  - ..predict_to_current_time..
  - ..smooth_lagged_data..
  - ..history_length..
  - ..reset_on_time_jump..
- control:
  - ..use_control..
  - ..control_config..
  - ..acceleration_limits..
  - ..deceleration_limits..
- noise:
  - ..process_noise_covariance..
  - ..initial_estimate_covariance..
  - ..dynamic_process_noise_covariance..

Ngoài ra, nó còn tạo các service:

- ..set_pose..
- ..enable..
- ..toggle..

và đăng ký subscriber cho toàn bộ sensor đã cấu hình.

**4.11.3 Cách ..loadParams().. dò sensor config**

Một điểm rất thực dụng trong file này là node không hard-code “chỉ có một IMU” hay “chỉ có một odom”.

Nó quét theo pattern:

- ..odom0.., ..odom1.., ...
- ..pose0.., ..pose1.., ...
- ..twist0.., ..twist1.., ...
- ..imu0.., ..imu1.., ...

Với mỗi sensor, code đọc:

- topic name
- .._config.. 15 phần tử
- queue size
- ngưỡng Mahalanobis
- cờ ..differential..
- cờ ..relative..
- các option khác như ..remove_gravitational_acceleration..

Nhờ vậy cùng một ..RosFilter.. có thể fuse rất nhiều nguồn sensor khác nhau mà không phải sửa code C++.

**4.11.4 Mỗi sensor cuối cùng đều được chuẩn hóa thành ..Measurement..**

Sau khi callback của sensor chạy xong, bước cuối luôn là gọi ..enqueueMeasurement()...

..Measurement.. được nhét vào queue sẽ chứa:

- ..measurement_..: vector state-space 15 chiều
- ..covariance_..: covariance cùng hệ tọa độ
- ..updateVector_..
- ..mahalanobisThresh_..
- ..time_..
- snapshot của control gần nhất

Điểm quan trọng là:

>trước khi vào ..filter_.processMeasurement().., mọi sensor đều đã được ép về cùng một format nội bộ.

Đó là lý do ..robot_localization.. có thể dùng chung cùng một EKF cho odom, pose, twist, IMU, GPS-derived odometry,...

**4.11.5 Hàng đợi measurement và lý do phải sắp theo thời gian**

..measurementQueue_.. là một priority queue. Mục tiêu là bảo đảm:

- measurement cũ hơn được xử lý trước
- measurement tương lai để lại cho vòng timer sau

Đây là một chi tiết rất quan trọng, vì trong hệ thống ROS thật:

- các topic không đến đồng bộ tuyệt đối
- có topic nhanh, topic chậm
- có message bị đến muộn

Nếu cứ xử lý “message nào đến callback trước thì fuse trước”, filter rất dễ sai thứ tự thời gian.

**4.11.6 ..integrateMeasurements().. là nơi queue được tiêu hóa**

Mỗi lần timer chạy, ..periodicUpdate().. sẽ gọi ..integrateMeasurements(curTime)...

Luồng của ..integrateMeasurements().. là:

1. nếu queue không rỗng:
   - lấy measurement sớm nhất
   - nếu nó cũ hơn state hiện tại và đang bật ..smoothLaggedData_.., gọi ..revertTo().. để quay filter về quá khứ
   - duyệt lần lượt các measurement có timestamp ..<= currentTime..
   - với từng measurement, gọi:

```text
filter_.processMeasurement(measurement)
```

2. nếu queue rỗng nhưng filter đã khởi tạo:
   - kiểm tra xem đã quá ..sensor_timeout.. chưa
   - nếu quá lâu không có sensor mới, bật nhánh predict-only đến hiện tại

3. nếu ..predict_to_current_time.. được bật, sau khi fuse xong queue vẫn predict thêm từ timestamp cuối cùng tới thời gian hiện tại.

Phần này chính là cầu nối giữa “thời gian ROS ngoài đời” và “predict/correct cycle” của ..FilterBase...

**4.11.7 Xử lý lagged data qua history**

Nếu bật ..smooth_lagged_data.., ..RosFilter.. không chỉ fuse rồi quên.

Nó còn lưu:

- ..measurementHistory_..
- ..filterStateHistory_..

Khi một measurement cũ đến muộn:

1. ..revertTo(time).. đưa filter quay về state gần nhất trước thời điểm đó
2. khôi phục lại các measurement cần thiết vào queue
3. chạy lại từ mốc đó đến hiện tại

Đây là lý do ..robot_localization.. vẫn xử lý được một số nguồn dữ liệu có độ trễ mà không phải bỏ hẳn measurement cũ.

**4.11.8 ..periodicUpdate().. là vòng lặp xuất bản chính**

Sau khi queue được xử lý, ..periodicUpdate()..:

1. gọi ..differentiateMeasurements().. để ước lượng gia tốc góc từ state tốc độ góc
2. lấy state hiện tại qua ..getFilteredOdometryMessage()..
3. tạo message ..odometry/filtered..
4. publish TF nếu cấu hình cho phép
5. optional publish ..accel/filtered..
6. cập nhật diagnostics và dọn lịch sử cũ

**4.11.9 Publish TF: đây là chỗ hay bị hiểu nhầm**

..RosFilter.. không publish TF theo đúng một kiểu cố định. Nó phụ thuộc vào ..world_frame...

**Trường hợp A: ..world_frame == odom_frame..**

Khi đó filter đang đóng vai “local EKF”. Node publish trực tiếp:

```text
odom -> base_link
```

**Trường hợp B: ..world_frame == map_frame..**

Khi đó filter đang đóng vai “global EKF”. Theo REP-105, ..odom.. phải liên tục còn ..map.. có thể nhảy.

Vì TF không cho một frame có hai parent, code không publish trực tiếp cả:

- ..map -> base_link..
- và ..odom -> base_link..

Thay vào đó nó:

1. lấy transform sẵn có ..odom -> base_link..
2. ghép với pose filter hiện tại ..map -> base_link..
3. suy ra rồi publish:

```text
map -> odom
```

Đây là chỗ cốt lõi giúp mô hình local EKF + global EKF của ..robot_localization.. tuân thủ REP-105.

**4.11.10 Một vài callback điều khiển node**

- ..setPoseCallback()..: reset filter và đặt lại state theo pose user cung cấp
- ..enableFilterSrvCallback()..: bật filter nếu nó đang disable
- ..toggleFilterProcessingCallback()..: tắt/bật việc xử lý measurement mới nhưng vẫn giữ node sống

Những callback này không làm thay đổi công thức EKF, nhưng rất hữu ích khi debug hoặc khi cần reinitialize trong runtime.

>**Cách hiểu ngắn gọn**
>
>`ros_filter.cpp` là lớp orchestration của ..robot_localization... Nó không tự viết công thức EKF, nhưng nó quyết định cách node đọc param, đăng ký sensor, xếp measurement theo thời gian, xử lý data đến muộn, gọi ..filter_.processMeasurement().., rồi publish state và TF ra thế giới ROS.

#### 4.12 `ros_filter.cpp` (Phần 2: Chuẩn hóa sensor message thành measurement)

Phần khó nhất của `ros_filter.cpp` không nằm ở publisher hay param, mà nằm ở chỗ biến đủ loại ROS message khác nhau thành cùng một vector state-space 15 chiều cho filter.

Đây là lý do file có ba hàm chuẩn hóa lớn:

- ..preparePose()..
- ..prepareTwist()..
- ..prepareAcceleration()..

Muốn hiểu ..robot_localization.. fuse sensor như thế nào, phải hiểu ba hàm này.

**4.12.1 Callback mức ngoài: tách message theo loại dữ liệu**

Các callback bên ngoài làm nhiệm vụ chia message thô thành đúng “mẩu thông tin” mà filter cần:

- ..odometryCallback()..:
  - tách ..nav_msgs/Odometry.. thành phần pose và twist
  - gửi tiếp vào ..poseCallback().. và ..twistCallback()..
- ..imuCallback()..:
  - tách ..sensor_msgs/Imu.. thành:
    - orientation
    - angular velocity
    - linear acceleration
  - rồi chuyển chúng lần lượt sang ..poseCallback().., ..twistCallback().., ..accelerationCallback()..

Nhờ cách tách này, lõi filter không cần biết “message gốc là Odometry hay IMU”; nó chỉ cần biết “đây là pose measurement”, “đây là twist measurement”,...

**4.12.2 Mẫu chung của ..poseCallback().., ..twistCallback().., ..accelerationCallback()..**

Ba callback này có cùng form:

1. bỏ qua message cũ hơn thời điểm reset
2. kiểm tra timestamp có lùi so với message trước không
3. tạo:
   - ..measurement..
   - ..measurementCovariance..
   - ..updateVectorCorrected..
4. gọi hàm ..prepareX().. tương ứng
5. nếu chuẩn hóa thành công, gọi ..enqueueMeasurement()..

Nói cách khác, callback bên ngoài chỉ là lớp kiểm tra và đóng gói; phần “biến đổi toán học” thật sự nằm trong các hàm ..prepareX()...

**4.12.3 ..preparePose()..: từ pose message sang state-space**

..preparePose().. là hàm dài và quan trọng nhất.

Luồng của nó có thể hiểu như sau:

**Bước 1. Đọc pose từ message**

- position được lấy từ ..msg->pose.pose.position..
- orientation quaternion được lấy từ ..msg->pose.pose.orientation..
- nếu quaternion rỗng toàn số 0, code tự sửa về identity quaternion để tránh nổ toán

**Bước 2. Xác định target frame**

File không fuse measurement trong frame gốc của sensor một cách mù quáng. Nó phải quyết định:

- measurement này cuối cùng sẽ được đưa về frame nào

Thường đích là ..world_frame.. hoặc ..base_link.. tùy loại sensor.

**Bước 3. Lookup TF**

Code gọi ..lookupTransformSafe().. để lấy transform:

- từ frame của measurement
- sang frame mà filter muốn dùng

Nếu cần, nó còn lookup thêm transform từ ..sourceFrame.. về ..base_link.. để xử lý các nguồn pose có origin khác gốc robot.

**Bước 4. Quay lại ..updateVector.. sau transform**

Đây là một chi tiết rất tinh:

user cấu hình sensor bằng một vector kiểu:

```text
x true, y false, yaw true, ...
```

Nhưng nếu sensor frame bị quay so với ..base_link.., thì thành phần “x của sensor” có thể không còn là “x của robot”.

Vì vậy code không dùng nguyên ..updateVector.. sau transform. Nó dựng các ma trận mask, quay chúng theo TF, rồi tính lại biến nào thực sự đang được đo trong frame mới.

Nói đơn giản:

>..preparePose().. không chỉ đổi số đo; nó còn đổi lại cả ý nghĩa của cấu hình sensor sau khi đổi hệ tọa độ.

**Bước 5. Quay covariance**

Covariance của pose cũng được quay tương ứng bằng ma trận xoay 6D.

Điều này rất quan trọng, vì measurement không chỉ có giá trị trung bình mà còn có độ tin cậy đi kèm. Nếu đổi frame mà không đổi covariance, filter sẽ hiểu sai uncertainty của sensor.

**Bước 6. Xử lý riêng cho IMU orientation**

Với IMU, orientation không thể xử lý y hệt pose sensor thường.

Lý do:

- ..frame_id.. của IMU thường là frame lắp đặt cảm biến
- nhưng orientation mà IMU báo lại là attitude của chính IMU trong thế giới

Do đó code:

1. trừ offset roll/pitch/yaw do cách lắp IMU
2. quay lại roll/pitch theo yaw offset nếu IMU gắn lệch ngang
3. sau khi đã sửa xong mounting offset, mới xem đó là orientation của robot

Đây là lý do IMU nghiêng/gắn lệch vẫn dùng được nếu TF base-link đến IMU được khai báo đúng.

**Bước 7. Chọn một trong 3 mode của pose**

Sau khi chuẩn hóa pose, ..preparePose().. đi vào một trong ba mode:

- **normal mode**:
  - fuse pose tuyệt đối sau khi transform
- **relative mode**:
  - measurement đầu tiên của sensor được coi là mốc 0
  - các measurement sau được trừ đi measurement đầu tiên
- **differential mode**:
  - measurement hiện tại trừ measurement trước
  - chia cho ..dt..
  - biến thành một twist measurement

Mode ..differential.. rất hay: cùng là dữ liệu pose, nhưng node biến nó thành velocity rồi fuse như twist. Đây là cách tránh để hai nguồn absolute pose “đè nhau” quá mạnh trong một số cấu hình.

**4.12.4 ..prepareTwist()..: từ twist message sang vận tốc trong base/world frame đúng**

..prepareTwist().. làm việc tương tự nhưng cho vận tốc:

1. đọc:
   - linear velocity
   - angular velocity
2. lookup TF tới target frame
3. quay cả vector measurement và update mask
4. quay covariance
5. ghi kết quả vào các state:
   - ..vx, vy, vz..
   - ..vroll, vpitch, vyaw..

Điểm quan trọng ở đây là sensor offset.

Nếu sensor đặt lệch khỏi gốc robot, thì khi robot quay:

- ngay cả khi sensor chỉ “đi vòng quanh tâm quay”
- nó vẫn có linear velocity do thành phần ..omega x r..

Code xử lý điều này bằng cách cộng hiệu ứng offset khi transform twist. Nhờ vậy twist measurement sau cùng phản ánh đúng vận tốc của gốc robot chứ không chỉ của vị trí cảm biến.

**4.12.5 ..prepareAcceleration()..: từ IMU linear acceleration sang state ..ax, ay, az..**

..prepareAcceleration().. dành cho linear acceleration từ IMU.

Luồng của nó là:

1. lấy ..linear_acceleration.. từ IMU
2. đọc covariance
3. lookup TF từ frame IMU sang target frame
4. nếu cấu hình ..remove_gravitational_acceleration.., trừ gia tốc trọng trường khỏi measurement
5. transform acceleration sang frame đích
6. sửa thêm các thành phần do offset cảm biến và chuyển động quay
7. quay covariance
8. ghi vào ..ax, ay, az..

Điểm khó hiểu nhất với người mới là bước trừ gravity.

Nếu IMU gửi “proper acceleration”, thì khi robot đứng yên nó vẫn đo khoảng ..9.81 m/s^2... Nếu fuse trực tiếp giá trị đó, filter sẽ tưởng robot đang tăng tốc lên trời. Vì vậy file này cho phép trừ trọng trường trước khi fuse.

**4.12.6 ..forceTwoD()..: ép measurement về robot phẳng**

Nếu bật ..two_d_mode.., bất kể sensor gốc gửi gì, code sẽ ép:

- ..z = 0..
- ..roll = 0..
- ..pitch = 0..
- ..vz = 0..
- ..vroll = 0..
- ..vpitch = 0..
- ..az = 0..

đồng thời gán covariance nhỏ cho các biến đó và bật update vector tương ứng.

Ý nghĩa là: filter không chỉ “bỏ qua 3D”, mà chủ động khóa các bậc tự do không mong muốn về mặt phẳng.

**4.12.7 ..copyCovariance()..: chuẩn hóa và cảnh báo dữ liệu covariance xấu**

Khi copy covariance từ ROS message vào ma trận Eigen, code cũng kiểm tra:

- variance quá lớn
- variance bằng 0
- variance âm

Nếu gặp dữ liệu xấu, node thêm diagnostic warning. Nhờ vậy nhiều lỗi cấu hình sensor được phát hiện sớm, thay vì chờ đến khi EKF nổ NaN.

**4.12.8 Lịch sử filter cho lagged data**

Phần cuối file có các helper:

- ..saveFilterState()..
- ..revertTo()..
- ..clearExpiredHistory()..

Chúng hỗ trợ cơ chế smoothing cho measurement đến muộn:

1. lưu snapshot state sau mỗi mốc thời gian
2. khi có measurement cũ, quay lại snapshot trước đó
3. đưa lại các measurement cần thiết vào queue
4. chạy lại filter tới hiện tại

Đây là phần khiến ..robot_localization.. vận hành “mềm” hơn trong hệ thống sensor thật, nơi timestamp không phải lúc nào cũng đẹp.

**4.12.9 ..differentiateMeasurements().. và ..accel/filtered..**

Ngoài state chính, file còn tự tính:

- ..angular_acceleration_..
- ..angular_acceleration_cov_..

bằng cách lấy đạo hàm của tốc độ góc qua thời gian.

Phần này không ảnh hưởng trực tiếp đến EKF predict/correct, nhưng phục vụ output ..accel/filtered.. nếu user muốn publish acceleration đã lọc.

>**Cách hiểu ngắn gọn**
>
>`ros_filter.cpp` phần chuẩn hóa sensor là nơi biến đủ loại ROS message thành cùng một ngôn ngữ nội bộ cho EKF. Nó lo chuyện transform frame, đổi covariance, xử lý sensor offset, bỏ gravity, hỗ trợ differential/relative mode, rồi mới đẩy measurement đã “làm sạch” vào bộ lọc.

#### 4.13 `ros_filter_utilities.cpp`

`ros_filter_utilities.cpp` là bộ helper phía ROS/TF của ..robot_localization...

Nó chủ yếu làm các việc sau:

- overload toán tử in cho:
  - ..tf2::Vector3..
  - ..tf2::Quaternion..
  - ..tf2::Transform..
- cung cấp ..getYaw()..
- cung cấp ..quatToRPY()..
- đổi qua lại giữa:
  - ..state vector.. và ..tf2::Transform..
  - transform thường và transform nghịch đảo
- quan trọng nhất là ..lookupTransformSafe()..

..lookupTransformSafe().. được dùng rất nhiều trong `ros_filter.cpp` và `navsat_transform.cpp`.

Nó thử:

1. lookup đúng timestamp được yêu cầu
2. nếu không có, fallback sang transform mới nhất
3. nếu ..targetFrame == sourceFrame.. thì trả về identity transform

Nhờ helper này, phần code lõi không phải tự lặp lại logic bắt exception TF ở mọi nơi.

>Nói ngắn gọn: `ros_filter_utilities.cpp` là lớp helper giúp các file ROS lõi làm việc với TF an toàn và gọn hơn.

#### 4.14 `ros_robot_localization_listener.cpp`

`ros_robot_localization_listener.cpp` là file dùng để **nghe output của ..robot_localization.. rồi cho phép truy vấn state theo thời gian và theo frame**.

Nó không phải EKF đang chạy trên robot; nó là lớp tiện ích đứng phía sau service/listener.

**4.14.1 Constructor: dựng một bộ nghe state có buffer**

Khi ..RosRobotLocalizationListener.. được tạo:

1. subscribe đồng bộ:
   - ..odometry/filtered..
   - ..accel/filtered..
2. đọc param:
   - ..buffer_size..
   - ..parameter_namespace..
   - ..filter_type..
   - ..process_noise_covariance..
3. tạo một ..RobotLocalizationEstimator..
4. đăng ký callback đồng bộ ..odomAndAccelCallback()..
5. chờ đến khi nhận được message đầu tiên để biết:
   - ..base_frame_id_..
   - ..world_frame_id_..

Ý tưởng là: listener không tự ước lượng từ sensor thô, mà nghe output đã lọc sẵn rồi lưu lại thành một buffer state có timestamp.

**4.14.2 ..odomAndAccelCallback()..: ghép odom + accel thành full state 15 chiều**

Khi có cặp message đồng bộ:

- ..nav_msgs::Odometry..
- ..geometry_msgs::AccelWithCovarianceStamped..

callback sẽ:

1. tạo ..EstimatorState..
2. lấy timestamp từ odom
3. lấy pose:
   - ..x, y, z..
   - ..roll, pitch, yaw..
4. lấy twist:
   - ..vx, vy, vz..
   - ..vroll, vpitch, vyaw..
5. lấy acceleration:
   - ..ax, ay, az..
6. copy covariance tương ứng
7. đẩy state vào ..estimator_->setState(state)..

Nói gọn: callback này biến output ROS của filter quay trở lại đúng cấu trúc state nội bộ, rồi lưu vào buffer thời gian.

**4.14.3 ..getState()..: trả lời “state ở thời điểm ..t.. là gì?”**

Đây là hàm quan trọng nhất của file.

Luồng của nó là:

1. hỏi ..estimator_->getState(time, estimator_state).. để lấy state gần nhất/extrapolated ở thời điểm yêu cầu
2. nếu user không chỉ định ..world_frame_id.., dùng luôn world frame của estimator
3. nếu user hỏi đúng state của ..base_link.. trong đúng world frame hiện tại, trả thẳng kết quả
4. nếu user hỏi một frame khác, file sẽ dùng TF để đổi state sang frame đó

**4.14.4 Đổi state từ ..base_link.. sang một frame con bất kỳ**

Giả sử user hỏi state của một frame con như:

- camera
- imu_link
- gps_link

thì file làm:

1. lookup transform từ ..base_link.. tới frame cần hỏi
2. kiểm tra frame cần hỏi có thật sự là con của ..base_link.. không
3. dựng pose của ..base_link.. từ state estimator
4. nhân thêm transform ..base -> target..
5. thu được pose của frame cần hỏi trong world frame mong muốn

Đây là lý do service listener không chỉ trả lời “robot ở đâu”, mà còn có thể trả lời “camera đang ở đâu”, miễn là camera là frame con hợp lệ của robot.

**4.14.5 Cách tính twist cho frame con**

Twist của frame con không thể copy nguyên twist của ..base_link.. vì nếu frame con lệch khỏi gốc robot, chuyển động quay của thân robot sẽ sinh ra một linear velocity phụ tại vị trí frame con.

Code xử lý bằng công thức trực giác:

- lấy twist của base
- cộng thêm thành phần ..omega x r.. do offset từ base đến frame con
- rồi xoay twist đó sang frame con

Nhờ vậy state của frame con có cả:

- pose đúng
- twist đúng

chứ không chỉ là pose đúng.

**4.14.6 Đổi world frame nếu user yêu cầu**

Nếu user muốn state trong một world frame khác world frame gốc của estimator, file sẽ:

1. lookup transform giữa hai world frame trong TF tree
2. nhân thêm transform này vào pose kết quả

Nói cách khác, listener không bị khóa vào đúng một world frame duy nhất, miễn là TF tree hiện có đủ liên kết hợp lệ.

**4.14.7 Cache quan hệ tổ tiên/con cháu trong TF**

File còn có helper ..findAncestor().. và bộ nhớ cache:

- ..ancestor_map..
- ..descendant_map..

Mục đích là tránh phải duyệt TF tree lại từ đầu mỗi lần user gọi query.

Nó đọc ..buffer.allFramesAsYAML().., rồi xác định:

- frame A có phải tổ tiên của frame B không
- frame B có phải con cháu của frame A không

Đây là chi tiết tối ưu hóa và kiểm tra hợp lệ, giúp listener từ chối những query “không có nghĩa” về mặt frame tree.

**4.14.8 Vai trò thật sự của file này trong hệ thống**

`ros_robot_localization_listener.cpp` không nằm trên đường đi online của EKF như `ros_filter.cpp`.

Nó hữu ích khi cần:

- query state ở thời gian bất kỳ
- đổi state sang frame con cụ thể
- viết service/debug tool quanh output của ..robot_localization..

Nó giống một “API đọc lịch sử state” hơn là một bộ lọc sensor.

>**Cách hiểu ngắn gọn**
>
>`ros_robot_localization_listener.cpp` là lớp đọc và truy vấn output của ..robot_localization... Nó nghe ..odometry/filtered.. và ..accel/filtered.., lưu chúng vào một buffer state có timestamp, rồi cho phép lấy lại state của ..base_link.. hoặc một frame con khác tại thời điểm bất kỳ bằng cách kết hợp buffer đó với TF tree.

---

### 5. Giải thích từng file cấu hình

#### 5.1 `Cấu hình kiểm tra hoạt động của EKF Local với IMU và Encoder`

##### 5.1.1 outdoor_waypoint_nav/params/ekf_se_odom.yaml

```yaml
frequency: 50           # Tần số EKF chạy, đơn vị Hz.
sensor_timeout: 0.1     # Nếu quá 0.1s không nhận được data thì coi như sensor bị timeout
two_d_mode: true        # false: chạy đầy đủ 3D; true: ép robot chạy mặt phẳng 2D
transform_time_offset: 0.0  # Dịch thời gian của TF được publish. 0 nghĩa là không cộng/trừ offset thời gian
transform_timeout: 0.0  # Thời gian chờ TF khi lookup transform. 0 nghĩa là không chờ, lấy ngay nếu có
reset_on_time_jump: true # Nếu thời gian ROS bị nhảy lùi/nhảy bất thường thì reset bộ lọc
print_diagnostics: true  # Publish thông tin diagnostics để kiểm tra 
debug: false            # Không ghi log debug chi tiết. Nếu true sẽ rất nặng và sinh file debug lớn
publish_tf: true        # EKF sẽ publish TF giữa odom_frame và base_link

map_frame: map
odom_frame: odom
base_link_frame: base_link
world_frame: odom      # world_frame mà EKF này dùng. Ở đây là odom => đây là EKF local không neo vào map/GPS trực tiếp, nếu config cho EKF global thì world_frame: map 
```
Inputs:
- /warthog_velocity_controller/odom
- /imu/data_covariance

Output (default robot_localization topic in this namespace):
- /outdoor_waypoint_nav/odometry/filtered

Config array của mỗi cảm biến là vector **15 phần tử boolean**, ánh xạ vào state vector:

```
[x, y, z,  roll, pitch, yaw,  vx, vy, vz,  vroll, vpitch, vyaw,  ax, ay, az]
 0  1  2    3     4     5     6   7   8      9      10      11    12  13  14
```

**Encoder odometry** (`/warthog_velocity_controller/odom`):
```yaml
odom0_config: [false, false, false,   # x, y, z: không dùng vị trí tích phân từ wheel odom
               false, false, false,   # roll, pitch, yaw:  không lấy góc từ wheel odom, (dễ trôi khi skid-steer quay tại chỗ)
               true,  true,  false,   # vx, vy: dùng vận tốc thẳng
               false, false, true,    # không lấy vận tốc góc từ wheel odom
               false, false, false]   # ax, ay, az: không có

odom0_queue_size: 10                         # Hàng đợi nhận message odom, giữ tối đa 10 bản tin để xử lý
odom0_nodelay: true                          # Tắt TCP delay, giảm độ trễ khi nhận sensor data
odom0_differential: false                    # Không lấy sai phân pose giữa 2 lần đo. Vì ở đây không fuse pose nên để false là hợp lý
odom0_relative: false                        # Không biến đo pose thành tương đối so với lần đo đầu. Không fuse pose nên không ảnh hưởng
odom0_pose_rejection_threshold:  2.0         # Ngưỡng loại bỏ đo pose nếu innovation quá lớn
odom0_twist_rejection_threshold: 2.0         # Ngưỡng loại bỏ đo twist/vận tốc nếu khác dự đoán EKF quá lớn
```
> Lý do không dùng vị trí: odometry tích phân sẽ drift theo thời gian. Chỉ lấy vận tốc tức thời — thông tin đáng tin hơn.

**IMU** (`imu/data_covariance`, topic có thể config covariance của IMU - `ma trận R` trong outdoor_waypoint_nav/scripts/imu_covariance_relay.py), chế độ `two_d_mode: true`:
```yaml
imu0_config: [false, false, false,   # vị trí khong dùng tích phân
              false, false, false,   # yaw đang bị sai số tích lũy rất lớn
              false, false, false,   # vận tốc thẳng: không dùng từ IMU
              false, false, true,    # vyaw: dùng angular velocity z
              false, false, false]   # ax, ay, az: không fuse gia tốc tuyến tính từ IMU

imu0_nodelay: true                           # Giảm độ trễ nhận dữ liệu IMU
imu0_differential: false                     # Không dùng sai phân orientation giữa hai lần đo
imu0_relative: true                          # Quy đổi orientation về tương đối so với lần đầu để output /odometry/filtered đúng hướng
imu0_queue_size: 10                          # Hàng đợi message IMU, tối đa 10 bản tin
imu0_remove_gravitational_acceleration: true # Nếu fuse gia tốc tuyến tính thì sẽ bỏ thành phần trọng lực
imu0_pose_rejection_threshold:         0.8   # Ngưỡng loại bỏ pose/orientation từ IMU nếu bất thường. 
imu0_twist_rejection_threshold:        0.8   # Ngưỡng loại bỏ twist IMU, ở đây áp dụng chủ yếu cho vyaw/gyro Z
use_control: false                           # Không dùng lệnh điều khiển cmd_vel/control input để dự đoán chuyển động
dynamic_process_noise_covariance: true       # Cho phép process noise thay đổi động theo trạng thái chuyển động
```

**Ma trận Q** (`process_noise_covariance`):
```yaml
process_noise_covariance: [0.02,  0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,      # noise của x = 0.02
                           0,     0.02,  0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,      # noise của y = 0.02
                           0,     0,     1e-6,  0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,      # noise của z rất nhỏ vì chạy 2D, không muốn z thay đổi
                           0,     0,     0,     1e-6,  0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,      # noise của roll rất nhỏ vì two_d_mode khóa roll
                           0,     0,     0,     0,     1e-6,  0,     0,     0,     0,     0,     0,     0,     0,     0,     0,      # noise của pitch rất nhỏ vì two_d_mode khóa pitch
                           0,     0,     0,     0,     0,     0.04,  0,     0,     0,     0,     0,     0,     0,     0,     0,      # noise của yaw = 0.04, cho phép hướng thay đổi tương đối linh hoạt
                           0,     0,     0,     0,     0,     0,     0.03,  0,     0,     0,     0,     0,     0,     0,     0,      # noise của vx = 0.03, tốc độ tiến/lùi có thể thay đổi
                           0,     0,     0,     0,     0,     0,     0,     0.01,  0,     0,     0,     0,     0,     0,     0,      # noise của vy = 0.01, ràng buộc vận tốc ngang tương đối chặt hơn vx
                           0,     0,     0,     0,     0,     0,     0,     0,     1e-6,  0,     0,     0,     0,     0,     0,      # noise của vz rất nhỏ vì robot chạy mặt phẳng
                           0,     0,     0,     0,     0,     0,     0,     0,     0,     1e-6,  0,     0,     0,     0,     0,      # noise của vroll rất nhỏ vì không dùng roll motion
                           0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     1e-6,  0,     0,     0,     0,      # noise của vpitch rất nhỏ vì không dùng pitch motion
                           0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0.03,  0,     0,     0,      # noise của vyaw = 0.03, cho phép tốc độ quay quanh Z thay đổi theo gyro
                           0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0.08,  0,     0,      # noise của ax = 0.08, mô hình gia tốc tiến/lùi khá linh hoạt
                           0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0.05,  0,      # noise của ay = 0.05
                           0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     1e-6]   # noise của az rất nhỏ vì không dùng chuyển động theo z

# initial_estimate_covariance cũng là ma trận 15x15.
# Nó mô tả độ không chắc chắn ban đầu của EKF tại thời điểm khởi động.
# Giá trị nhỏ => EKF rất tin giá trị ban đầu.
# Giá trị lớn => EKF ít tin giá trị ban đầu, sẽ nhanh chóng để sensor kéo trạng thái về đúng.
#
# Thứ tự đường chéo vẫn là:
# x, y, z, roll, pitch, yaw, vx, vy, vz, vroll, vpitch, vyaw, ax, ay, az
```

**Ma trận P0** (`initial_estimate_covariance`):
```yaml
initial_estimate_covariance: [1e-4, 0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,     # độ không chắc chắn ban đầu của x rất nhỏ
                              0,    1e-4, 0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,     # độ không chắc chắn ban đầu của y rất nhỏ
                              0,    0,    1e-9, 0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,     # z gần như bị khóa ngay từ đầu
                              0,    0,    0,    1.0,  0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,     # roll ban đầu không chắc chắn lớn, nhưng two_d_mode sẽ ép về 0
                              0,    0,    0,    0,    1.0,  0,    0,    0,    0,    0,    0,    0,    0,    0,    0,     # pitch ban đầu không chắc chắn lớn, nhưng two_d_mode sẽ ép về 0
                              0,    0,    0,    0,    0,    1e-3, 0,    0,    0,    0,    0,    0,    0,    0,    0,     # yaw ban đầu khá chắc, nhưng vẫn cho phép gyro Z cập nhật dần
                              0,    0,    0,    0,    0,    0,    1e-3, 0,    0,    0,    0,    0,    0,    0,    0,     # vx ban đầu khá chắc
                              0,    0,    0,    0,    0,    0,    0,    1e-3, 0,    0,    0,    0,    0,    0,    0,     # vy ban đầu khá chắc
                              0,    0,    0,    0,    0,    0,    0,    0,    1.0,  0,    0,    0,    0,    0,    0,     # vz ban đầu không chắc, nhưng 2D sẽ không cho dùng thực sự
                              0,    0,    0,    0,    0,    0,    0,    0,    0,    1.0,  0,    0,    0,    0,    0,     # vroll ban đầu không chắc
                              0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    1.0,  0,    0,    0,    0,     # vpitch ban đầu không chắc
                              0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    1e-3, 0,    0,    0,     # vyaw ban đầu khá chắc, sẽ được IMU gyro Z cập nhật
                              0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    1.0,  0,    0,     # ax ban đầu không chắc
                              0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    1.0,  0,     # ay ban đầu không chắc
                              0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    1.0]  # az ban đầu không chắc
```



**Cách navsat_transform hoạt động:**
1. Nhận GPS fix đầu tiên → lưu làm **datum** (gốc tọa độ local)
2. Mỗi GPS fix tiếp theo → chuyển lat/lon → XY offset từ datum (qua phép chiếu UTM)
3. Dùng yaw từ `imu/data` để align heading giữa GPS frame và robot frame
4. Publish `odometry/gps`: vị trí XY trong map frame, covariance từ GPS message

---

#### 5.2 `Cấu hình kiểm tra hoạt động của Dual EKF và Navsat_transform_node`

##### 5.2.1 outdoor_waypoint_nav/params/ekf_se_odom.yaml

```yaml

```
Inputs:
- /warthog_velocity_controller/odom
- /imu/data_covariance

Output (default robot_localization topic in this namespace):
- /outdoor_waypoint_nav/odometry/filtered

##### 5.1.2 config/ekf_map.yaml

```yaml
world_frame: map   # EKF này sống trong map frame

odom1: odometry/gps              # output của navsat_transform
odom1_config: [true,  true,  false,   # x, y: dùng vị trí tuyệt đối
               false, false, false,
               false, false, false,
               false, false, false,
               false, false, false]
```

Ma trận `process_noise_covariance` của `ekf_map` có **Q(x,x) = Q(y,y) = 1.0** (lớn hơn `ekf_odom`), cho phép GPS kéo vị trí về đúng toạ độ tuyệt đối mà không bị cản trở.

##### 5.1.3 config/navsat.yaml

```yaml
delay: 3.0         # Chờ 3 giây để GPS đạt fix ổn định trước khi tính datum
zero_altitude: true        # Bỏ qua độ cao (xe mặt đất)
broadcast_utm_transform: true    # Publish TF utm→map để xem trong RViz
publish_filtered_gps: true       # Publish gps/filtered để so sánh với GPS raw
magnetic_declination_radians: 0.0  # Điều chỉnh theo vị trí thực tế
```

**Cách navsat_transform hoạt động:**
1. Nhận GPS fix đầu tiên → lưu làm **datum** (gốc tọa độ local)
2. Mỗi GPS fix tiếp theo → chuyển lat/lon → XY offset từ datum (qua phép chiếu UTM)
3. Dùng yaw từ `imu/data` để align heading giữa GPS frame và robot frame
4. Publish `odometry/gps`: vị trí XY trong map frame, covariance từ GPS message

---
### 6. Cảm biến mô phỏng — đã có sẵn trong URDF

Clearpath đã tích hợp sẵn tất cả sensor plugin trong `warthog_description/urdf/warthog.gazebo`.  
**Không cần thêm bất kỳ node GPS giả nào.**

| Cảm biến | Plugin Gazebo | Topic publish | Tần số |
|----------|--------------|---------------|--------|
| **IMU** | `libhector_gazebo_ros_imu.so` | `imu/data` | 50 Hz |
| **GPS** | `libhector_gazebo_ros_gps.so` | `/navsat/fix` | 20 Hz |
| **Encoder** | `diff_drive_controller` (qua `gazebo_ros_control`) | `/warthog_velocity_controller/odom` | 50 Hz |

Plugin IMU đã mô phỏng cả **drift** và **Gaussian noise** thực tế:
```xml
<accelDrift>0.005 0.005 0.005</accelDrift>
<accelGaussianNoise>0.005 0.005 0.005</accelGaussianNoise>
<rateDrift>0.005 0.005 0.005</rateDrift>
<rateGaussianNoise>0.005 0.005 0.005</rateGaussianNoise>
```

Plugin GPS dùng datum từ biến môi trường (đặt trước khi roslaunch):
```bash
export GAZEBO_WORLD_LAT=21.0285   # Hà Nội — HVKTQS
export GAZEBO_WORLD_LON=105.8542
# Mặc định nếu không set: lat=49.9, lon=8.9 (Đức)
```

#### Vấn đề tên topic khác nhau giữa sim và outdoor

| | Sim (Gazebo plugin) | Outdoor (thật) |
|--|--|--|
| Encoder | `/warthog_velocity_controller/odom` | `/warthog_velocity_clearpath/odom` |
| GPS | `/navsat/fix` | `gps/fix` |
| IMU | `imu/data` | `imu/data` ✓ |

File config (`ekf_odom.yaml`, `ekf_map.yaml`) dùng tên topic outdoor làm mặc định.  
`ekf_sim.launch` điều chỉnh bằng hai cách:

```xml
<!-- Override param odom0 cho EKF nodes -->
<param name="odom0" value="/warthog_velocity_controller/odom"/>

<!-- Remap GPS topic cho navsat_transform -->
<remap from="gps/fix" to="/navsat/fix"/>
```

---

### 7. Điểm quan trọng: tắt EKF mặc định của Warthog

`warthog_control/launch/control.launch` đã có sẵn một `ekf_localization_node` không cấu hình gì. Nếu để nó chạy song song sẽ gây **xung đột TF** (`odom → base_link` bị hai node publish).

`ekf_sim.launch` tắt nó bằng:
```xml
<include file="$(find warthog_control)/launch/control.launch">
  <arg name="enable_ekf" value="false"/>
</include>
```

Với `ekf_outdoor.launch`, các node điều khiển Warthog thật phải được khởi động với `ENABLE_EKF=false`:
```bash
export ENABLE_EKF=false
roslaunch warthog_control control.launch
```

---

### 8. Build và chạy

#### Build
```bash
cd ~/warthog_ekf/
catkin_make
source devel/setup.bash
```

#### Chạy nhánh mô phỏng
```bash
# Chạy Gazebo + Rviz + Model + Dual EKF
roslaunch outdoor_waypoint_nav outdoor_waypoint_nav_sim.launch

# Chạy Collect waypoint và following waypoint
roslaunch outdoor_waypoint_nav joy_launch_control_sim.launch
```

#### Chạy nhánh outdoor thật
```bash
# Đảm bảo các driver trên warthog đã chạy sau đó
roslaunch outdoor_waypoint_nav outdoor_waypoint_nav.launch

# Kiểm tra độ chính xác EKF Local bằng cách chạy hình vuông
roslaunch outdoor_waypoint_nav eval_outdoor.launch

# Kiểm tra kết quả bằng đồ  thị 
rosrun outdoor_waypoint_nav plot_results.py
```

---

### 9. Kiểm tra sau khi chạy

#### Kiểm tra topics đang publish
```bash
rostopic list | grep -E "filtered|gps|odom"
# Phải thấy:
#   /odometry/filtered        ← ekf_odom output
#   /odometry/filtered_map    ← ekf_map output
#   /odometry/gps             ← navsat_transform output
#   /gps/fix                  ← GPS input
#   /gps/filtered             ← GPS sau filter (so sánh)
```

#### Kiểm tra TF tree
```bash
rosrun tf view_frames    # tạo file PDF cây TF
# Phải có chuỗi: map → odom → base_link
```

#### Kiểm tra tần số
```bash
rostopic hz /odometry/filtered       # phải ≈ 30 Hz
rostopic hz /odometry/filtered_map   # phải ≈ 30 Hz
rostopic hz /gps/fix                 # phải ≈ 10 Hz (GPS F9P)
```

#### Kiểm tra covariance
```bash
rostopic echo /odometry/filtered | grep -A 36 covariance
# Covariance x,y (phần tử [0] và [7]) phải nhỏ và ổn định khi xe đứng yên
```

#### Xem trong RViz

RViz tự động mở cùng lúc với Gazebo/outdoor — không cần lệnh thêm:

```bash
# Sim: RViz mở cùng Gazebo
roslaunch warthog_ekf ekf_sim.launch

# Outdoor: RViz mở cùng EKF nodes
roslaunch warthog_ekf ekf_outdoor.launch
```

Config file: `warthog_ekf/rviz/ekf.rviz`. Xem chi tiết ở **Mục 16**.

---

### 10. Hiệu chỉnh thông số

#### 10.1 Khi EKF quá tin cảm biến → output giật cục
Tăng giá trị tương ứng trong `process_noise_covariance` (Q):
```yaml
# Ví dụ: EKF quá nhạy với noise GPS → tăng Q(x,x), Q(y,y)
process_noise_covariance: [5.0, 0, ..., 0, 5.0, ...]
#                           ↑ x                ↑ y
```

#### 10.2 Khi EKF phản ứng quá chậm với GPS → vị trí lag
Giảm Q(x,x), Q(y,y) trong `ekf_map.yaml` — hoặc kiểm tra lại covariance của GPS message.

#### 10.3 Kiểm tra covariance GPS có hợp lý không
```bash
rostopic echo /gps/fix | grep -A 9 position_covariance
# F9P standalone: ~1.0–9.0 (m²)
# F9P RTK fix:    ~0.0004–0.001 (m²)
# Nếu = 0.0: driver chưa set, navsat_transform sẽ crash hoặc hoạt động sai
```

#### 10.4 Heading offset — lỗi phổ biến nhất
Nếu robot đi thẳng nhưng quỹ đạo trong map bị lệch góc:
```yaml
# navsat.yaml
yaw_offset: 1.5708   # nếu IMU báo 0 khi nhìn về North (thay vì East)
magnetic_declination_radians: -0.0175   # Hà Nội
```

#### 10.5 Delay khởi động
Nếu `ekf_map` không nhận `odometry/gps` ngay từ đầu → tăng `delay` trong `navsat.yaml`:
```yaml
delay: 5.0   # chờ 5 giây thay vì 3 giây
```

---

### 11. Topics tóm tắt

| Topic | Type | Node publish | Ý nghĩa |
|-------|------|-------------|---------|
| `imu/data` | `sensor_msgs/Imu` | IMU driver | Input: hướng + angular vel + accel |
| `/warthog_velocity_clearpath/odom` | `nav_msgs/Odometry` | warthog_control | Input: vận tốc encoder |
| `gps/fix` | `sensor_msgs/NavSatFix` | GPS F9P driver | Input: vị trí GPS tuyệt đối |
| `odometry/filtered` | `nav_msgs/Odometry` | ekf_odom | Output odom-frame (dùng cho nav stack) |
| `odometry/gps` | `nav_msgs/Odometry` | navsat_transform | GPS trong local frame |
| `odometry/filtered_map` | `nav_msgs/Odometry` | ekf_map | Output map-frame (vị trí tuyệt đối) |
| `gps/filtered` | `sensor_msgs/NavSatFix` | navsat_transform | GPS sau EKF (debug) |

---

### 12. Đánh giá chất lượng EKF ở hai tầng

#### 12.1 Ý nghĩa của hai tầng output

```
Tầng 1 — ekf_odom   →  odometry/filtered
  Trả lời: "Robot đang di chuyển NHƯ THẾ NÀO?"
  - Liên tục, ổn định, không bị gián đoạn dù GPS mất
  - Covariance tăng dần khi di chuyển lâu (drift tích lũy)
  - Dùng cho: nav stack velocity, short-term motion

Tầng 2 — ekf_map    →  odometry/filtered_map
  Trả lời: "Robot đang ở ĐÂU trên bản đồ thế giới?"
  - Bị ảnh hưởng bởi GPS nhảy, nhưng ổn định hơn GPS raw
  - Covariance giảm khi có GPS, tăng khi mất GPS
  - Dùng cho: global localization, waypoint navigation
```

#### 12.2 Quan sát covariance — chỉ số sức khỏe EKF

Covariance matrix trong `nav_msgs/Odometry` là ma trận 6×6 (row-major):

```
Index:  [ 0  1  2  3  4  5 ]    → hàng x
        [ 6  7  8  9 10 11 ]    → hàng y
        [12 13 14 15 16 17 ]    → hàng z
        [18 19 20 21 22 23 ]    → hàng roll
        [24 25 26 27 28 29 ]    → hàng pitch
        [30 31 32 33 34 35 ]    → hàng yaw

Cov(x,x)   = index  0   ← variance vị trí x (m²)
Cov(y,y)   = index  7   ← variance vị trí y (m²)
Cov(yaw,yaw)= index 35  ← variance góc quay (rad²)
```

**Giá trị tham chiếu:**

| Chỉ số | Tốt | Chấp nhận | Cần xem lại |
|--------|-----|-----------|-------------|
| Cov(x,x) tầng 1 khi đứng yên | < 0.01 | 0.01–0.1 | > 0.1 |
| Cov(x,x) tầng 2 khi có GPS F9P | < 0.5 | 0.5–2.0 | > 2.0 |
| Cov(yaw,yaw) | < 0.001 | 0.001–0.01 | > 0.01 |

```bash
# Xem covariance tầng 1 liên tục (cập nhật 1 Hz)
rostopic echo -n 1 /odometry/filtered | python3 -c "
import sys, yaml
d = yaml.safe_load(sys.stdin.read())
c = d['pose']['covariance']
print(f'Cov x={c[0]:.6f}  y={c[7]:.6f}  yaw={c[35]:.6f}')
"

# So sánh covariance tầng 1 vs tầng 2
watch -n 1 "rostopic echo -n 1 /odometry/filtered_map 2>/dev/null | \
  grep -A 37 'covariance' | head -3"
```

#### 12.3 Dùng `ekf_monitor.py` — monitor real-time

Script `scripts/ekf_monitor.py` trong gói tự động in báo cáo hai tầng mỗi giây:

```bash
# Terminal riêng, chạy song song với ekf_sim/ekf_outdoor
rosrun warthog_ekf ekf_monitor.py

# Tùy chỉnh ngưỡng
rosrun warthog_ekf ekf_monitor.py _v_threshold:=0.02 _drift_warn_m:=0.05 _report_hz:=2.0
```

Output mẫu khi bình thường:
```
────────────────────────────────────────────────────────────
[Tầng 1 — ekf_odom]  (world = odom, không có GPS)
  Vị trí :  x=  1.234 m   y= -0.056 m
  |vel|  : 0.0012 m/s  (ĐỨNG YÊN)
  Cov x  :  0.0023   Cov y:  0.0021   Cov yaw:  0.0004
  Drift khi đứng yên: 0.0031 m

[Tầng 2 — ekf_map]   (world = map, có GPS)
  Vị trí :  x=  1.198 m   y= -0.071 m
  Cov x  :  0.2450   Cov y:  0.2312
  Drift khi đứng yên: 0.0089 m

  Lệch tầng 1 vs 2: 0.043 m  (map−odom: Δx=−0.036 Δy=−0.015)

[GPS raw]
  lat=21.0285123  lon=105.8542456  cov=  0.2500 m²
────────────────────────────────────────────────────────────
```

Output mẫu khi có vấn đề:
```
  Drift khi đứng yên: 0.0821 m  !! DRIFT !!    ← màu đỏ
  Cov x  :  3.4521                              ← màu đỏ, covariance quá lớn
  Lệch tầng 1 vs 2: 8.341 m                    ← màu đỏ, GPS và odom không khớp
```

#### 12.4 Xem trong RViz — so sánh trực quan hai tầng

RViz tự động mở khi chạy launch file (xem **Mục 16**). Config được load từ:

```bash
warthog_ekf/rviz/ekf.rviz
```

**Điều cần quan sát:**
- Quỹ đạo **xanh lá** (`odometry/filtered`) phải mượt, không giật — tầng 1 không có GPS
- Quỹ đạo **xanh dương** (`odometry/filtered_map`) bám sát GPS — tầng 2 có GPS
- Đường **vàng** (`odometry/gps`) là GPS thô đã convert — thường nhảy hơn hai đường kia
- Khi GPS mất: đường xanh dương tiếp tục di chuyển theo encoder, dần tách xa đường vàng

---

### 13. Phát hiện và chẩn đoán hiện tượng trôi (drift) khi đứng yên

#### 13.1 Drift là gì và tại sao xảy ra?

Khi robot **đứng hoàn toàn yên** mà vị trí `odometry/filtered` vẫn thay đổi — đó là drift.

```
Nguyên nhân theo thứ tự phổ biến:

1. IMU gyro bias  →  vyaw ≠ 0 khi đứng yên
                  →  EKF tích phân vyaw  →  yaw drift
                  →  yaw sai → vx/vy chiếu sai hướng  →  position drift

2. IMU accel bias →  ax ≠ 0 khi đứng yên (gravity không bù đủ)
                  →  EKF tích phân ax  →  vx drift  →  position drift

3. Q quá lớn     →  EKF trust mô hình động lực quá nhiều
                  →  noise nhỏ trong cảm biến bị khuếch đại

4. Encoder noise  →  rung động của xe gây encoder tick giả
                  →  vx ≠ 0 nhỏ khi đứng yên

5. GPS jump       →  GPS nhảy vị trí → navsat_transform bơm sai vào ekf_map
                  →  chỉ ảnh hưởng tầng 2
```

#### 13.2 Quy trình phát hiện từng bước

**Bước 1 — Xác nhận xe đứng yên thật sự**
```bash
# Xem vận tốc encoder thô (chưa qua EKF)
rostopic echo /warthog_velocity_controller/odom | grep -A 3 "twist:"
# linear.x, linear.y phải < 0.005 m/s khi đứng yên
```

**Bước 2 — Tách drift IMU gyro (yaw drift thuần túy)**
```bash
# Xem angular velocity z của IMU thô — phải gần 0 khi đứng yên
rostopic echo /imu/data | grep -A 3 "angular_velocity:"
# |angular_velocity.z| < 0.01 rad/s là chấp nhận được
# Nếu > 0.05 rad/s: gyro bias cao, cần IMU calibration
```

**Bước 3 — Tách drift IMU accel**
```bash
# linear_acceleration sau khi trừ gravity phải ≈ 0
rostopic echo /imu/data | grep -A 3 "linear_acceleration:"
# Với imu0_remove_gravitational_acceleration: true, az ≈ 0
# linear_acceleration.x, .y phải < 0.1 m/s² khi đứng yên
```

**Bước 4 — Xem yaw trong odometry có thay đổi không**
```bash
rostopic echo /odometry/filtered | python3 -c "
import sys, yaml, math
for line in sys.stdin:
    try:
        d = yaml.safe_load(line)
        q = d['pose']['pose']['orientation']
        yaw = math.atan2(2*(q['w']*q['z']+q['x']*q['y']),
                         1-2*(q['y']**2+q['z']**2))
        print(f'yaw = {math.degrees(yaw):.4f} deg')
    except: pass
" 2>/dev/null | head -20
```

**Bước 5 — Phân biệt drift tầng 1 vs tầng 2**

```bash
# Chạy monitor 60 giây khi đứng yên, ghi kết quả
rosrun warthog_ekf ekf_monitor.py _report_hz:=2.0 2>&1 | tee /tmp/drift_log.txt

# Phân tích sau
grep "Drift" /tmp/drift_log.txt
```

| Kịch bản | Tầng 1 drift | Tầng 2 drift | Nguyên nhân |
|----------|-------------|-------------|-------------|
| Cả hai drift | Có | Có | IMU gyro/accel bias hoặc Q quá lớn |
| Chỉ tầng 2 | Không | Có | GPS nhảy đang kéo ekf_map |
| Tầng 1 nhỏ, tầng 2 lớn | Nhỏ | Lớn | navsat heading offset sai |
| Cả hai ổn định | Không | Không | EKF hoạt động đúng |

#### 13.3 Xử lý từng loại drift

**Drift do IMU bias (tầng 1):**
```yaml
# ekf_odom.yaml — giảm tin tưởng vào ax, ay của IMU
imu0_config: [false, false, false,
              false, false, true,
              false, false, false,
              false, false, true,
              false, false, false]   # ← tắt ax, ay nếu bias quá lớn
```

**Drift do Q quá lớn:**
```yaml
# Giảm các phần tử Q tương ứng với state đang drift
# Ví dụ yaw drift: giảm Q(yaw,yaw) = phần tử [5,5] → index 80
process_noise_covariance: [..., 0.001, ...]   # Q(yaw) từ 0.01 → 0.001
#                                ↑ index 80
```

**Drift tầng 2 do GPS nhảy:**
```yaml
# navsat.yaml — tăng delay để GPS ổn định hơn
delay: 5.0

# ekf_map.yaml — tăng R GPS (tin GPS ít hơn)
# Cách làm: tăng covariance trong message GPS
# Hoặc: giảm Q(x,x), Q(y,y) → EKF bám encoder chặt hơn, GPS kéo ít hơn
process_noise_covariance: [0.1, 0, ..., 0, 0.1, ...]   # giảm từ 1.0 → 0.1
```

---

### 14. Hiệu chỉnh tham số EKF — ảnh hưởng của từng tham số

#### 14.1 Bản đồ tham số → hành vi

```
                    ┌─────────────────────────────────────────────┐
                    │           PROCESS NOISE Q                   │
                    │                                             │
         Q nhỏ ────▶│  EKF bám mô hình chặt                      │◀──── Q lớn
         (tin mô    │  Output mượt hơn                           │      (tin cảm biến
          hình)     │  Chậm theo cảm biến                         │       nhiều hơn)
                    │  Nguy cơ: bỏ qua thay đổi thật              │      Output giật
                    └─────────────────────────────────────────────┘

                    ┌─────────────────────────────────────────────┐
                    │        MEASUREMENT NOISE R                  │
                    │  (lấy từ covariance trong message cảm biến) │
         R nhỏ ────▶│  EKF tin cảm biến nhiều                     │◀──── R lớn
         (cảm biến  │  Output bám sát measurement                 │      (cảm biến
          chính xác)│  Nguy cơ: nhạy với noise                    │       không tin cậy)
                    │                                             │      EKF ít phản ứng
                    └─────────────────────────────────────────────┘
```

#### 14.2 Từng tham số quan trọng trong `ekf_odom.yaml` / `ekf_map.yaml`

**`frequency`** — Tần số chạy vòng lặp EKF
```yaml
frequency: 30   # Hz
# Tăng → latency thấp hơn, tốn CPU hơn
# Giảm → latency cao, có thể bỏ qua measurement
# Khuyến nghị: ≥ 2× tần số cảm biến chậm nhất (GPS 10 Hz → dùng 30 Hz)
```

**`sensor_timeout`** — Thời gian chờ tối đa một cảm biến
```yaml
sensor_timeout: 0.1   # giây
# Nếu cảm biến im lặng > 0.1s: EKF tiếp tục predict (không dừng)
# Tăng nếu cảm biến chậm và hay bị timeout giả
```

**`two_d_mode`** — Chỉ ước lượng x, y, yaw
```yaml
two_d_mode: true
# true:  bỏ z, roll, pitch → ổn định hơn cho xe mặt đất
# false: cần nếu xe đi trên địa hình dốc hoặc có IMU 3D tốt
```

**`odom0_differential`** — Dùng delta thay vì giá trị tuyệt đối
```yaml
odom0_differential: false
# false (mặc định): dùng giá trị vận tốc trực tiếp
# true:  lấy hiệu giữa hai pose liên tiếp → dùng khi odom publish pose tuyệt đối
#        và bị drift (không phải vận tốc)
```

**`imu0_remove_gravitational_acceleration`**
```yaml
imu0_remove_gravitational_acceleration: true
# Bắt buộc true nếu IMU báo linear_acceleration bao gồm gravity
# Nếu IMU đã tự trừ gravity: đặt false để tránh trừ 2 lần
# Cách kiểm tra: đứng yên, đọc imu/data.linear_acceleration.z
#   ≈ +9.81 → IMU chưa trừ → đặt true
#   ≈  0.00 → IMU đã trừ   → đặt false
```

#### 14.3 Ma trận `process_noise_covariance` — tuning thực tế

Ma trận 15×15, nhưng chỉ cần chỉnh đường chéo chính (15 phần tử):

```
Index đường chéo:
  Q[0]  = Q(x,x)     ← vị trí x
  Q[7]  = Q(y,y)     ← vị trí y
  Q[35] = Q(yaw,yaw) ← góc quay   [index trong mảng 1D = hàng×15+cột]

Thực tế mảng 1D 225 phần tử:
  Q(x,x)   → phần tử 0   (hàng 0, cột 0)
  Q(y,y)   → phần tử 16  (hàng 1, cột 1)  [1×15+1=16]
  Q(z,z)   → phần tử 32  (hàng 2, cột 2)
  Q(r,r)   → phần tử 48  (hàng 3, cột 3)
  Q(p,p)   → phần tử 64  (hàng 4, cột 4)
  Q(yaw)   → phần tử 80  (hàng 5, cột 5)
  Q(vx,vx) → phần tử 96  (hàng 6, cột 6)
  Q(vy,vy) → phần tử 112 (hàng 7, cột 7)
  Q(vyaw)  → phần tử 176 (hàng 11,cột 11)
  Q(ax,ax) → phần tử 192 (hàng 12,cột 12)
  Q(ay,ay) → phần tử 208 (hàng 13,cột 13)
```

**Bảng giá trị khởi điểm và ý nghĩa:**

| Tham số | Giá trị mặc định | Hiệu ứng khi tăng | Hiệu ứng khi giảm |
|---------|-----------------|-------------------|-------------------|
| Q(x,x), Q(y,y) | 1e-3 (odom), 1.0 (map) | Vị trí theo GPS nhanh hơn | Vị trí bám encoder chặt hơn |
| Q(yaw,yaw) | 0.01 | Yaw xoay theo IMU nhanh | Yaw ổn định hơn, chậm cập nhật |
| Q(vx,vx), Q(vy,vy) | 0.5 | Vận tốc thay đổi nhanh | Vận tốc mượt hơn |
| Q(ax,ax), Q(ay,ay) | 0.3 | Gia tốc thay đổi nhanh | Gia tốc ổn định |

#### 14.4 Workflow hiệu chỉnh theo phương pháp tăng dần

```
Bước 1: Bắt đầu với Q lớn (tin cảm biến nhiều)
        → quan sát xem output có giật không

Bước 2: Giảm Q dần cho đến khi output mượt nhưng
        vẫn theo kịp chuyển động thật

Bước 3: Test drift khi đứng yên (mục 13)
        → nếu drift: xác định nguồn → điều chỉnh tham số nguồn đó

Bước 4: Test với chuyển động nhanh, chuyển hướng đột ngột
        → ekf_map có lag không? → tăng Q(x,x), Q(y,y)

Bước 5: Test mất GPS 30 giây rồi GPS về lại
        → ekf_map có nhảy không? → tăng delay trong navsat.yaml
```

**Thử nhanh thay đổi tham số mà không cần restart:**
```bash
# Xem tham số hiện tại của ekf_odom
rosparam get /ekf_odom

# Thay đổi một giá trị Q trực tiếp (không cần restart)
# Lưu ý: robot_localization đọc params lúc khởi động,
# cần restart node sau khi đổi yaml
rosnode kill /ekf_odom
roslaunch warthog_ekf ekf_sim.launch   # sẽ restart node
```

---

### 15. Ghi rosbag và phân tích hậu kỳ

#### 15.1 Ghi rosbag với script có sẵn

```bash
# Cấp quyền thực thi (một lần)
chmod +x ~/cnn25ws_dev/src/warthog_ekf/scripts/record_ekf.sh

# Ghi khi chạy sim
./record_ekf.sh sim

# Ghi khi chạy outdoor
./record_ekf.sh outdoor

# Giới hạn 3 phút
./record_ekf.sh sim 180

# File lưu tại ~/bags/ekf_sim_YYYYMMDD_HHMMSS.bag
```

Hoặc ghi thủ công nhanh:
```bash
rosbag record -O /tmp/ekf_test.bag \
  /imu/data \
  /warthog_velocity_controller/odom \
  /navsat/fix \
  /odometry/filtered \
  /odometry/filtered_map \
  /odometry/gps \
  /gps/filtered \
  /tf /tf_static
```

#### 15.2 Xem thông tin bag

```bash
rosbag info ~/bags/ekf_sim_*.bag

# Output mẫu:
# path:     ekf_sim_20260423_103045.bag
# size:     45.2 MB
# duration: 3:00s
# messages: 18450
# topics:
#   /imu/data               9000 msgs  50.0 Hz
#   /odometry/filtered      5400 msgs  30.0 Hz
#   /odometry/filtered_map  5400 msgs  30.0 Hz
#   /navsat/fix             3600 msgs  20.0 Hz
```

#### 15.3 Replay bag để chạy lại phân tích

```bash
# Terminal 1: roscore
roscore

# Terminal 2: play bag (dùng sim time)
rosbag play ~/bags/ekf_sim_*.bag --clock --pause
# Space: pause/resume, s: step 1 frame, q: quit

# Terminal 3: chạy ekf_monitor trên dữ liệu đã ghi
rosrun warthog_ekf ekf_monitor.py
```

**Lưu ý quan trọng khi replay:**
```bash
# Phải set use_sim_time = true
rosparam set /use_sim_time true
rosbag play ekf_test.bag --clock
```

#### 15.4 Phân tích offline bằng Python

```python
# phân tích bag file
import rosbag
import numpy as np
import matplotlib.pyplot as plt

bag = rosbag.Bag('~/bags/ekf_sim_test.bag')

# Thu thập vị trí hai tầng
t_odom, x_odom, y_odom = [], [], []
t_map,  x_map,  y_map  = [], [], []
t_gps,  x_gps,  y_gps  = [], [], []
cov_x_odom = []
cov_x_map  = []

for topic, msg, t in bag.read_messages(topics=[
        '/odometry/filtered',
        '/odometry/filtered_map',
        '/odometry/gps']):
    ts = t.to_sec()
    if topic == '/odometry/filtered':
        t_odom.append(ts)
        x_odom.append(msg.pose.pose.position.x)
        y_odom.append(msg.pose.pose.position.y)
        cov_x_odom.append(msg.pose.covariance[0])
    elif topic == '/odometry/filtered_map':
        t_map.append(ts)
        x_map.append(msg.pose.pose.position.x)
        y_map.append(msg.pose.pose.position.y)
        cov_x_map.append(msg.pose.covariance[0])
    elif topic == '/odometry/gps':
        t_gps.append(ts)
        x_gps.append(msg.pose.pose.position.x)
        y_gps.append(msg.pose.pose.position.y)

bag.close()

# Plot quỹ đạo
fig, axes = plt.subplots(1, 2, figsize=(14, 6))

ax1 = axes[0]
ax1.plot(x_odom, y_odom, 'b-',  label='ekf_odom (tầng 1)', linewidth=1.5)
ax1.plot(x_map,  y_map,  'r-',  label='ekf_map (tầng 2)',  linewidth=1.5)
ax1.plot(x_gps,  y_gps,  'g.',  label='GPS raw (odometry/gps)', markersize=3)
ax1.set_xlabel('X (m)'); ax1.set_ylabel('Y (m)')
ax1.set_title('Quỹ đạo'); ax1.legend(); ax1.grid(True); ax1.axis('equal')

# Plot covariance theo thời gian
ax2 = axes[1]
t0 = min(t_odom[0], t_map[0])
ax2.plot([t - t0 for t in t_odom], cov_x_odom, 'b-', label='Cov(x) tầng 1')
ax2.plot([t - t0 for t in t_map],  cov_x_map,  'r-', label='Cov(x) tầng 2')
ax2.set_xlabel('Thời gian (s)'); ax2.set_ylabel('Variance x (m²)')
ax2.set_title('Covariance theo thời gian'); ax2.legend(); ax2.grid(True)

plt.tight_layout()
plt.savefig('/tmp/ekf_analysis.png', dpi=150)
plt.show()
print("Đã lưu: /tmp/ekf_analysis.png")
```

Lưu đoạn code trên vào `scripts/analyze_bag.py`:
```bash
python3 ~/cnn25ws_dev/src/warthog_ekf/scripts/analyze_bag.py
```

#### 15.5 Các chỉ số cần ghi lại sau mỗi lần test

```bash
# In tóm tắt nhanh từ bag
rosbag play ekf_test.bag --topics /odometry/filtered_map --clock -r 10 &

rostopic echo /odometry/filtered_map | python3 -c "
import sys, yaml, math, statistics
xs, ys = [], []
for line in sys.stdin:
    try:
        d = yaml.safe_load(line)
        xs.append(d['pose']['pose']['position']['x'])
        ys.append(d['pose']['pose']['position']['y'])
    except: pass
    if len(xs) > 1000: break
print(f'X range: {min(xs):.3f} → {max(xs):.3f} m')
print(f'Y range: {min(ys):.3f} → {max(ys):.3f} m')
print(f'X std: {statistics.stdev(xs):.4f} m')
"
```

| Chỉ số ghi lại | Lý do |
|----------------|-------|
| Drift tầng 1 khi đứng yên 60s | Baseline chất lượng IMU + encoder |
| Drift tầng 2 khi đứng yên 60s | GPS stability |
| Covariance x,y tầng 1 trung bình | EKF confidence |
| Lệch max giữa tầng 1 vs tầng 2 | GPS-IMU alignment |
| Thời gian GPS lock ban đầu | navsat delay setting |

---

### 16. Visualize với RViz

#### 16.1 Tích hợp sẵn trong launch file

RViz tự động mở cùng lúc với hệ thống — không cần terminal riêng:

```bash
# Mô phỏng: Gazebo + EKF + RViz mở cùng lúc
roslaunch warthog_ekf ekf_sim.launch

# Thực tế ngoài trời: EKF + RViz mở cùng lúc
roslaunch warthog_ekf ekf_outdoor.launch
```

Config RViz nằm tại: `src/warthog_ekf/rviz/ekf.rviz`

Nếu muốn mở RViz riêng (không qua launch file):
```bash
rviz -d $(rospack find warthog_ekf)/rviz/ekf.rviz
```

#### 16.2 Các display trong `ekf.rviz`

| Display | Topic | Màu | Ý nghĩa |
|---------|-------|-----|---------|
| **RobotModel** | `robot_description` | — | Mô hình 3D xe Warthog |
| **TF** | — | — | Chỉ hiện `map`, `odom`, `base_link` |
| **Path** | `/odometry/filtered` | Xanh lá | Quỹ đạo EKF odom (tầng 1: encoder + IMU) |
| **Odometry** | `/odometry/filtered` | Xanh lá | Mũi tên hướng và vận tốc tức thời |
| **Path** | `/odometry/filtered_map` | Xanh dương | Quỹ đạo EKF map (tầng 2: encoder + IMU + GPS) |
| **Path** | `/odometry/gps` | Vàng | GPS thô đã chuyển sang local frame |
| **Grid** | — | Xám | Lưới nền 50×50 ô |

**Fixed Frame:** `map` — tất cả display hiển thị trong cùng một frame tuyệt đối.  
**Camera:** theo sát `base_link`, nhìn từ góc 55° xuống, cách xe 20 m.

#### 16.3 Giải thích trực quan

```
Trong RViz nhìn từ trên xuống:

          ╔════════════════════════════════╗
          ║  • • • • GPS raw (vàng)        ║  ← nhảy, rộng
          ║   ~~~~~~~~~~~                  ║
          ║  ────────────────              ║  ← EKF map (xanh dương): mượt + GPS
          ║  ──────────────                ║  ← EKF odom (xanh lá): mượt, không GPS
          ║                                ║
          ║       [Warthog model]          ║
          ╚════════════════════════════════╝

Khi xe đứng yên:
  - Xanh lá và xanh dương: gần như trùng nhau, không di chuyển (EKF tốt)
  - Vàng: có thể dao động nhẹ (GPS noise ~0.5 m)

Khi xe di chuyển:
  - Xanh lá: mượt, bám theo encoder + IMU
  - Xanh dương: bám gần GPS, có thể hơi giật khi GPS update
  - Vàng: nhảy rời rạc mỗi 50 ms (20 Hz GPS)

Khi GPS mất tín hiệu:
  - Xanh lá: tiếp tục bình thường (không dùng GPS)
  - Xanh dương: tiếp tục bằng encoder, dần tách xa vàng
  - Vàng: dừng update
```

#### 16.4 Cây TF cần thấy trong RViz

Bật **TF display** → chọn tab **Tree** để kiểm tra:

```
map
 └── odom               ← do ekf_map publish
      └── base_link     ← do ekf_odom publish
           ├── imu_link
           ├── front_laser
           └── ... (các link khác của Warthog)
```

Nếu thiếu `map → odom`: `ekf_map` chưa nhận được `odometry/gps` từ `navsat_transform`.  
Nếu thiếu `odom → base_link`: `ekf_odom` chưa khởi động hoặc chưa nhận sensor data.

#### 16.5 Thêm display thủ công trong RViz

Nếu muốn thêm display không có trong config mặc định:

```
Trong RViz:
  1. Click nút "Add" (góc dưới trái panel Displays)
  2. Chọn loại display phù hợp:

  ┌─────────────────────────────────────────────────────┐
  │ Loại display  │ Dùng để xem                         │
  ├─────────────────────────────────────────────────────┤
  │ Path          │ Quỹ đạo di chuyển theo thời gian     │
  │ Odometry      │ Mũi tên vị trí + hướng hiện tại      │
  │ TF            │ Cây transform giữa các frame         │
  │ RobotModel    │ Mô hình 3D xe                        │
  │ NavSatFix     │ Điểm GPS trực tiếp trên bản đồ       │
  │ LaserScan     │ Dữ liệu LiDAR                        │
  │ MarkerArray   │ Marker tuỳ chỉnh từ node ROS         │
  └─────────────────────────────────────────────────────┘

  3. Nhập topic tương ứng vào ô "Topic"
  4. Chỉnh màu, kích thước trong panel bên dưới
```

**Lưu config sau khi chỉnh:**
```bash
# Trong RViz: File → Save Config
# hoặc Ctrl+S → tự động ghi vào ekf.rviz
```

#### 16.6 Troubleshoot RViz

**RViz mở nhưng không thấy robot model:**
```bash
# Kiểm tra robot_description đã được publish chưa
rosparam get /robot_description | head -5
# Nếu trống: description.launch chưa chạy
```

**Display báo "No transform from [odom] to [map]":**
```bash
# ekf_map chưa publish TF map→odom
# Kiểm tra ekf_map có nhận odometry/gps không
rostopic hz /odometry/gps
# Nếu = 0: navsat_transform chưa publish → chờ GPS fix
```

**Path không vẽ đường:**
```bash
# Fixed Frame phải là 'map' (góc trên của panel Displays)
# Topic phải đúng: /odometry/filtered (có dấu /)
rostopic echo /odometry/filtered | head -20   # kiểm tra topic có data không
```

**RViz không tự mở khi chạy launch file:**
```bash
# Kiểm tra rviz đã được cài
which rviz   # phải ra /opt/ros/noetic/bin/rviz
# Nếu không có: sudo apt install ros-noetic-rviz
```

---

### 17. Giải thích chi tiết `ekf_monitor.py`

Script monitor chất lượng EKF real-time tại `scripts/ekf_monitor.py`. Chạy song song với hệ thống, không can thiệp vào EKF.

#### 17.1 Hằng số và hàm tiện ích ở module level

```python
RED    = "\033[91m"
YELLOW = "\033[93m"
GREEN  = "\033[92m"
CYAN   = "\033[96m"
RESET  = "\033[0m"
```

Mã ANSI escape để tô màu terminal. `RESET` bắt buộc phải có sau mỗi đoạn màu, nếu không toàn bộ terminal sẽ bị nhuốm màu.

```python
EARTH_RADIUS = 6378137.0   # bán kính Trái Đất (m) — hệ WGS84
```

```python
def latlon_dist(lat1, lon1, lat2, lon2):
    dy = math.radians(lat2 - lat1) * EARTH_RADIUS
    dx = math.radians(lon2 - lon1) * EARTH_RADIUS * math.cos(math.radians((lat1+lat2)/2))
    return math.sqrt(dx*dx + dy*dy)
```

Chuyển độ chênh lệch lat/lon → khoảng cách mét. Dùng phép xấp xỉ phẳng (flat-earth) — hợp lệ khi hai điểm cách nhau < vài km. `cos(lat_trung_bình)` hiệu chỉnh độ thu hẹp kinh tuyến khi ra xa xích đạo: ở Hà Nội (lat≈21°), 1° kinh độ ≈ 103 km thay vì 111 km.

---

#### 17.2 `__init__` — Khởi tạo node

**Bước 1 — Đọc tham số:**

```python
rospy.init_node("ekf_monitor")
self.v_threshold = rospy.get_param("~v_threshold", 0.02)  # m/s
self.report_hz   = rospy.get_param("~report_hz",   1.0)   # Hz
self.drift_warn  = rospy.get_param("~drift_warn_m", 0.05) # m
```

Dấu `~` nghĩa là **private parameter** — tên đầy đủ là `/ekf_monitor/v_threshold`. Tham số private tránh xung đột tên với các node khác. Giá trị mặc định nằm sau dấu phẩy — node vẫn chạy được nếu không truyền tham số nào.

**Bước 2 — Khai báo biến trạng thái:**

```python
self.odom_pos   = None   # (x, y) vị trí tầng 1
self.odom_vel   = 0.0    # |v| m/s từ twist
self.odom_cov_x = None   # variance x từ covariance matrix
self.odom_cov_y = None
self.odom_cov_yaw = None

self.static_ref_odom   = None  # vị trí lúc bắt đầu đứng yên
self.static_drift_odom = 0.0   # drift tích lũy khi đứng yên
```

Tương tự cho tầng 2 (`map_*`) và GPS (`gps_lat`, `gps_lon`, `gps_cov`). Tất cả khởi tạo `None` — dùng `None` thay vì `0` để phân biệt "chưa nhận data" với "nhận data = 0".

**Bước 3 — Tự detect topic GPS:**

```python
gps_topic = rospy.get_param("~gps_topic", "")
if not gps_topic:
    published = [t for t, _ in rospy.get_published_topics()]
    gps_topic = "/navsat/fix" if "/navsat/fix" in published else "gps/fix"
```

`rospy.get_published_topics()` trả về list các `(topic_name, topic_type)`. List comprehension `[t for t, _ in ...]` bỏ phần type, chỉ lấy tên topic. Sau đó kiểm tra `/navsat/fix` (topic của Gazebo plugin) có đang được publish không — nếu có thì đang ở chế độ sim, ngược lại dùng `gps/fix` (outdoor F9P).

**Bước 4 — Subscribe và tạo timer:**

```python
rospy.Subscriber("odometry/filtered",     Odometry,  self._cb_odom)
rospy.Subscriber("odometry/filtered_map", Odometry,  self._cb_map)
rospy.Subscriber(gps_topic,               NavSatFix, self._cb_gps)

rospy.Timer(rospy.Duration(1.0 / self.report_hz), self._report)
rospy.spin()
```

`rospy.Timer` gọi `_report` đúng theo tần số `report_hz` (mặc định 1 Hz). `rospy.spin()` block thread chính, giữ node chạy và xử lý callbacks trong vòng lặp sự kiện của ROS.

---

#### 17.3 `_cb_odom` — Callback tầng 1

```python
def _cb_odom(self, msg):
    p = msg.pose.pose.position
    t = msg.twist.twist.linear
    self.odom_pos = (p.x, p.y)
    self.odom_vel = math.sqrt(t.x**2 + t.y**2)

    c = msg.pose.covariance      # list 36 phần tử (ma trận 6×6 row-major)
    self.odom_cov_x   = c[0]    # hàng 0, cột 0 → var(x)
    self.odom_cov_y   = c[7]    # hàng 1, cột 1 → var(y)   [1×6+1=7]
    self.odom_cov_yaw = c[35]   # hàng 5, cột 5 → var(yaw) [5×6+5=35]

    self._update_drift("odom")
```

`nav_msgs/Odometry` có cấu trúc lồng nhau: `pose.pose.position` (không phải `pose.position`). Lớp ngoài `pose` là `PoseWithCovariance`, lớp trong `pose.pose` mới là `Pose` thực sự.

Covariance là ma trận 6×6 biểu diễn độ bất định của `[x, y, z, roll, pitch, yaw]`. Chỉ cần 3 phần tử đường chéo tương ứng với x, y, yaw — đó là `c[0]`, `c[7]`, `c[35]`.

`odom_vel` tính bằng **norm vận tốc thẳng**: `|v| = √(vx² + vy²)`. Không dùng `vz` vì xe di chuyển 2D.

---

#### 17.4 `_cb_map` và `_cb_gps`

```python
def _cb_map(self, msg):
    p = msg.pose.pose.position
    self.map_pos   = (p.x, p.y)
    c = msg.pose.covariance
    self.map_cov_x = c[0]
    self.map_cov_y = c[7]
    self._update_drift("map")
```

Đơn giản hơn `_cb_odom`: không cần velocity (dùng chung `odom_vel` để phán đoán "đứng yên").

```python
def _cb_gps(self, msg):
    self.gps_lat = msg.latitude
    self.gps_lon = msg.longitude
    self.gps_cov = msg.position_covariance[0]  # variance x ≈ variance y
```

`sensor_msgs/NavSatFix` có trường `position_covariance` là ma trận 3×3 (9 phần tử) theo thứ tự `[EE, EN, EU, NE, NN, NU, UE, UN, UU]`. Phần tử `[0]` là variance theo hướng East (≈ variance x trong local frame). Với GPS đẳng hướng thì `cov[0] ≈ cov[4]` (variance North ≈ variance East).

---

#### 17.5 `_update_drift` — Logic phát hiện drift

```python
def _update_drift(self, tier):
    if self.odom_vel is None:
        return

    if tier == "odom" and self.odom_pos:
        if self.odom_vel < self.v_threshold:       # xe đứng yên?
            if self.static_ref_odom is None:
                self.static_ref_odom = self.odom_pos   # lưu mốc
            else:
                dx = self.odom_pos[0] - self.static_ref_odom[0]
                dy = self.odom_pos[1] - self.static_ref_odom[1]
                self.static_drift_odom = math.sqrt(dx**2 + dy**2)
        else:                                      # xe đang chạy
            self.static_ref_odom  = None           # reset mốc
            self.static_drift_odom = 0.0
```

**State machine 2 trạng thái:**

```
RUNNING (odom_vel ≥ threshold):
    static_ref = None, drift = 0

STATIC (odom_vel < threshold):
    Lần đầu vào: lưu vị trí hiện tại làm mốc
    Các lần sau:  tính khoảng cách từ mốc = drift
```

Mỗi lần callback được gọi (30 Hz), hàm này chạy và cập nhật `static_drift`. Nếu EKF tốt, drift sẽ gần 0 dù đứng lâu. Nếu IMU có bias, drift tăng dần theo thời gian → cảnh báo.

---

#### 17.6 `_fmt_cov` và `_fmt_drift` — Format màu

```python
def _fmt_cov(self, val):
    if val is None:
        return "  N/A  "
    color = GREEN if val < 0.1 else (YELLOW if val < 1.0 else RED)
    return f"{color}{val:7.4f}{RESET}"
```

Dấu `:7.4f` nghĩa là: tổng 7 ký tự, 4 chữ số sau dấu thập phân → các số thẳng hàng khi in ra terminal.

```python
def _fmt_drift(self, val, threshold):
    color = GREEN if val < threshold * 0.5 else (YELLOW if val < threshold else RED)
    warn  = f"  {RED}!! DRIFT !!{RESET}" if val >= threshold else ""
    return f"{color}{val:.4f}{RESET} m{warn}"
```

Ngưỡng chia làm 3 vùng: tốt (< 50% threshold), chú ý (50–100%), nguy hiểm (> 100% → in thêm `!! DRIFT !!`).

---

#### 17.7 `_report` — In báo cáo theo timer

```python
def _report(self, _event):
    sep = "─" * 60
    lines = [...]          # build list các dòng text
    print("\n".join(lines))
```

Tham số `_event` là `rospy.TimerEvent` chứa thông tin thời điểm gọi — không dùng nên đặt tên `_event` (convention Python: `_` nghĩa là "biến không dùng").

Dùng `lines` list rồi `"\n".join()` thay vì nhiều lệnh `print()` riêng lẻ — đảm bảo toàn bộ báo cáo xuất hiện **cùng lúc** (một lần write), tránh bị xen lẫn output từ node khác.

```python
rospy.loginfo_throttle(1, "\n" + sep)
```

`loginfo_throttle(interval, msg)` chỉ log tối đa 1 lần mỗi `interval` giây — tránh spam ROS log với separator line.

**So sánh hai tầng:**
```python
dx = self.map_pos[0] - self.odom_pos[0]
dy = self.map_pos[1] - self.odom_pos[1]
d  = math.sqrt(dx**2 + dy**2)
```

Tầng 1 (odom) và tầng 2 (map) về lý thuyết không cần khớp hoàn toàn vì chúng ở hai frame khác nhau (`odom` vs `map`). Nhưng nếu lệch > 5m nghĩa là GPS đang kéo ekf_map ra xa so với ekf_odom — thường do heading offset hoặc datum sai.

---

#### 17.8 Cách đọc output nhanh

```
Cov x = 0.002  → EKF rất tự tin (xanh)
Cov x = 0.5    → bình thường khi có GPS (vàng)
Cov x = 3.5    → GPS mất hoặc IMU bias lớn (đỏ)

Drift = 0.003 m         → đứng yên hoàn toàn (xanh)
Drift = 0.082 m !!DRIFT!! → IMU đang tích lũy sai số (đỏ)

Lệch 1 vs 2 = 0.04 m   → GPS và odom khớp (xanh)
Lệch 1 vs 2 = 8.3 m    → GPS lệch hướng hoặc datum sai (đỏ)
```

**Tham số tuỳ chỉnh:**
```bash
rosrun warthog_ekf ekf_monitor.py \
  _v_threshold:=0.01 \    # nhạy hơn với "đứng yên" (mặc định 0.02)
  _drift_warn_m:=0.03 \   # cảnh báo sớm hơn   (mặc định 0.05)
  _report_hz:=2.0 \       # báo cáo 2 Hz        (mặc định 1.0)
  _gps_topic:=/navsat/fix # ghi đè detect tự động
```
