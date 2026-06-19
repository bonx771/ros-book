# Chapter 2

## Kết nối và thử nghiệm lần 1

---

### 1. Mục tiêu

Chương này trình bày quy trình thiết lập kết nối mạng và chuẩn bị hệ thống cho lần thử nghiệm đầu tiên. Các công việc chính bao gồm:

- Thiết lập địa chỉ IP cho máy tính Jetson và máy tính điều khiển từ xa
- Kết nối Jetson bằng Ethernet và máy tính điều khiển từ xa bằng Wi-Fi
- Đồng bộ thời gian giữa các máy tính
- Kiểm tra kết nối với Warthog và LiDAR
- Hiệu chuẩn IMU trước khi vận hành robot

> **Lưu ý:** Địa chỉ IP của Jetson được gán bằng lệnh `ip addr add` chỉ có hiệu lực tạm thời và sẽ mất sau khi khởi động lại máy tính.

---

### 2. Chuẩn bị kết nối

Trước khi cấu hình mạng, cần thực hiện các bước sau:

1. Kết nối Warthog, Jetson và LiDAR qua Ethernet; kết nối máy tính điều khiển từ xa qua Wi-Fi vào cùng mạng `192.168.166.0/24`.
2. Bật nguồn Warthog và LiDAR.
3. Đảm bảo dây Ethernet được kết nối chắc chắn.
4. Giữ robot đứng yên tại vị trí bằng phẳng để chuẩn bị hiệu chuẩn IMU.

Các thiết bị sử dụng dải mạng `192.168.166.0/24`:

| Thiết bị | Địa chỉ IP |
|---|---:|
| Máy tính trên Warthog | `192.168.166.1` |
| Máy tính điều khiển từ xa | `192.168.166.102` |
| Máy tính Jetson | `192.168.166.207` |
| LiDAR | `192.168.166.200` |

---

### 3. Thiết lập IP cho máy tính Jetson

Máy tính Jetson được nối với Warthog qua Ethernet và sử dụng địa chỉ IP `192.168.166.207`.

Trước tiên, tắt Wi-Fi để tránh hệ điều hành lựa chọn sai giao diện mạng:

```bash
nmcli radio wifi off
```

Gán địa chỉ IP cho giao diện Ethernet `eth0` và kích hoạt giao diện:

```bash
sudo ip addr add 192.168.166.207/24 dev eth0
sudo ip link set eth0 up
```

Kiểm tra lại địa chỉ vừa thiết lập:

```bash
ip -4 addr show dev eth0
```

Kết quả phải hiển thị địa chỉ `192.168.166.207/24`.

> Nếu hệ thống báo `RTNETLINK answers: File exists`, địa chỉ IP có thể đã được gán từ trước. Hãy dùng lệnh kiểm tra phía trên trước khi cấu hình lại.

---

### 4. Đồng bộ thời gian trên Jetson

Thời gian giữa các máy tính phải được đồng bộ để timestamp của dữ liệu ROS, IMU, LiDAR và odometry không bị sai lệch.

Khởi động lại dịch vụ Chrony:

```bash
sudo systemctl restart chrony
```

Kiểm tra trạng thái đồng bộ:

```bash
systemctl status chrony --no-pager
chronyc tracking
```

---

### 5. Thiết lập máy tính điều khiển từ xa

Máy tính điều khiển từ xa không nối trực tiếp với Warthog bằng dây Ethernet. Máy tính này kết nối qua Wi-Fi tới bộ phát thuộc cùng mạng với Warthog, Jetson và LiDAR, đồng thời sử dụng địa chỉ IP tĩnh `192.168.166.102`.

Bật Wi-Fi và kiểm tra các mạng có thể kết nối:

```bash
nmcli radio wifi on
nmcli device wifi list
```

Kết nối tới mạng Wi-Fi điều khiển:

```bash
nmcli device wifi connect "<TEN_WIFI>" password "<MAT_KHAU_WIFI>"
```

Xác định tên profile Wi-Fi đang hoạt động:

```bash
nmcli connection show --active
```

Gán địa chỉ IP tĩnh cho profile Wi-Fi:

```bash
sudo nmcli connection modify "<TEN_PROFILE_WIFI>" \
  ipv4.method manual \
  ipv4.addresses 192.168.166.102/24
sudo nmcli connection up "<TEN_PROFILE_WIFI>"
```

Thay `<TEN_WIFI>`, `<MAT_KHAU_WIFI>` và `<TEN_PROFILE_WIFI>` bằng thông tin mạng thực tế. Sau đó kiểm tra máy đã nhận đúng địa chỉ:

```bash
ip -4 addr
```

Kết quả phải hiển thị địa chỉ `192.168.166.102/24` trên giao diện Wi-Fi.

Khởi động lại Chrony và kiểm tra đồng bộ thời gian:

```bash
sudo systemctl restart chrony
chronyc tracking
```

Kiểm tra kết nối từ máy tính điều khiển từ xa đến Warthog và Jetson:

```bash
ping -c 4 192.168.166.1
ping -c 4 192.168.166.207
```

---

### 6. Kiểm tra địa chỉ IP của LiDAR

LiDAR phải sử dụng địa chỉ IP `192.168.166.200`. Kiểm tra kết nối bằng lệnh:

```bash
ping -c 4 192.168.166.200
```

Có thể kiểm tra thêm thiết bị trong bảng láng giềng mạng:

```bash
ip neigh show 192.168.166.200
```

Nếu nhận được phản hồi từ lệnh `ping`, LiDAR đang hoạt động và có thể truy cập tại địa chỉ IP đã cấu hình. Nếu không có phản hồi, cần kiểm tra nguồn LiDAR, dây Ethernet, địa chỉ IP của máy tính và cấu hình subnet.

---

### 7. Hiệu chuẩn IMU

Sau khi hoàn thành kết nối mạng và đồng bộ thời gian, tiến hành hiệu chuẩn IMU. Trong suốt quá trình này, phải giữ Warthog đứng yên, không rung lắc và không di chuyển robot.

Tại workspace chứa gói `imu_pkg`, chạy:

```bash
source devel/setup.bash
roslaunch imu_pkg start_calib.launch
```

Launch file mặc định đặt thời gian hiệu chuẩn là `480` giây, tương đương **8 phút**. Sau khi chạy lệnh:

1. Không di chuyển hoặc tác động lên robot.
2. Theo dõi thông báo đếm ngược trên terminal.
3. Chờ đủ 8 phút cho đến khi chương trình thông báo hiệu chuẩn thành công.
4. Không khởi chạy các thuật toán điều hướng khi IMU chưa hiệu chuẩn xong.

Nếu IMU sử dụng cổng serial khác `/dev/ttyUSB0`, có thể chỉ định lại cổng:

```bash
roslaunch imu_pkg start_calib.launch serial_port:=/dev/ttyUSB1
```

---

### 8. Kết nối điều khiển ROS qua WebSocket

Sau khi IMU hiệu chuẩn thành công, thiết lập kênh điều khiển giữa máy tính Jetson và máy tính điều khiển từ xa. Hai chương trình trong phần này đều được chạy trên **máy tính Jetson điều khiển trung tâm** tại địa chỉ `192.168.166.207`.

Máy tính điều khiển từ xa không cần tham gia trực tiếp vào ROS graph. Thay vào đó, giao diện điều khiển kết nối tới Jetson qua WebSocket, sau đó gửi và nhận dữ liệu ROS thông qua `rosbridge_server`.

#### 8.1 Khởi chạy ROS Bridge

Mở terminal thứ nhất trên Jetson, source workspace và chạy:

```bash
source /home/cuong/warthog_full/devel/setup.bash
roslaunch rosbridge_server rosbridge_websocket.launch
```

Theo mặc định, `rosbridge_websocket` mở WebSocket tại cổng `9090`. Từ máy tính điều khiển từ xa, giao diện HMI kết nối tới địa chỉ:

```text
ws://192.168.166.207:9090
```

Về nguyên lý, `rosbridge_server` chuyển đổi dữ liệu giữa WebSocket và ROS. Nhờ đó, ứng dụng web trên máy tính điều khiển từ xa có thể publish, subscribe topic và gọi service ROS bằng dữ liệu JSON mà không cần chạy ROS trực tiếp trên trình duyệt.

Có thể kiểm tra cổng WebSocket trên Jetson bằng lệnh:

```bash
ss -lnt | grep 9090
```

#### 8.2 Khởi chạy Launch Manager

Giữ terminal chạy ROS Bridge, sau đó mở terminal thứ hai trên Jetson:

```bash
source /home/cuong/warthog_full/devel/setup.bash
rosrun aloam_velodyne launch_manager.py
```

`launch_manager.py` hoạt động như một bộ quản lý tiến trình ROS. Node nhận lệnh JSON từ topic `/hmi/launch_command`, kiểm tra tên chương trình trong danh sách cho phép `LAUNCH_MAP`, rồi khởi chạy hoặc dừng tiến trình tương ứng. Trạng thái thực thi được gửi ngược lại qua topic `/hmi/launch_status` để giao diện điều khiển từ xa hiển thị cho người vận hành.

Luồng điều khiển tổng quát:

```text
Máy tính điều khiển từ xa
        |
        | WebSocket: ws://192.168.166.207:9090
        v
rosbridge_websocket trên Jetson
        |
        | /hmi/launch_command
        v
launch_manager.py
        |
        | Khởi chạy hoặc dừng roslaunch/rosrun
        v
Các node ROS trên Jetson
        |
        | /hmi/launch_status
        +--------------------------> Giao diện điều khiển từ xa
```

Trong suốt quá trình thử nghiệm, phải giữ cả terminal chạy `rosbridge_websocket` và terminal chạy `launch_manager.py`. Nếu một trong hai tiến trình bị dừng, máy tính điều khiển từ xa sẽ không thể gửi lệnh launch hoặc nhận trạng thái đầy đủ.

---

### 9. Kiểm tra trước thử nghiệm

Chỉ bắt đầu thử nghiệm khi đáp ứng đầy đủ các điều kiện sau:

- Jetson có địa chỉ `192.168.166.207`
- Máy tính điều khiển từ xa có địa chỉ `192.168.166.102`
- Có thể `ping` tới Warthog tại `192.168.166.1`
- Có thể `ping` tới LiDAR tại `192.168.166.200`
- Dịch vụ Chrony đang hoạt động trên các máy tính
- IMU đã hoàn thành quá trình hiệu chuẩn 8 phút
- WebSocket đang hoạt động tại `ws://192.168.166.207:9090`
- Node `launch_manager.py` đang chạy trên Jetson

Sau khi các bước trên hoàn tất, hệ thống đã sẵn sàng để khởi chạy các node ROS và tiến hành thử nghiệm lần đầu.
