# Phan chia chan ESP32-S3 va dau noi

## Trang thai so do

Day la so do GPIO da duoc nguoi dung dong y. X.STEP/X.DIR/ENABLE la cau hinh mot truc da co; cac day cong tac da duoc dau va cac GPIO cong tac da duoc khai bao trong firmware kiem tra. STEP/DIR Y/Z moi chi la khai bao theo so do, chua duoc xac nhan dau noi voi driver.

Truoc khi dau day, doi chieu pinout dung model ESP32-S3 va CNC shield dang co. So GPIO duoi day la GPIO cua ESP32-S3, khong phai so chan tren dau cam shield. Khong gia dinh shield CNC Shield chuan co cung cach routing voi bo hien tai.

## Bang GPIO

| Chuc nang | GPIO ESP32-S3 | Trang thai | Ghi chu |
|---|---:|---|---|
| STEP truc X | 4 | Dang dung | Firmware hien tai; noi den X.STEP |
| DIR truc X | 5 | Dang dung | Firmware hien tai; noi den X.DIR |
| ENABLE driver | 6 | Dang dung | Active LOW theo firmware; da noi chung theo xac nhan, can xac nhan EN ca ba driver hoat dong dung |
| STEP truc Y | 7 | Da dau; nguoi dung xac nhan truc Y hoat dong | Noi den Y.STEP |
| DIR truc Y | 8 | Da dau; nguoi dung xac nhan truc Y hoat dong | Noi den Y.DIR |
| STEP truc Z | 9 | Da dau; nguoi dung xac nhan truc Z hoat dong sau khi thay A4988 | Noi den Z.STEP |
| DIR truc Z | 10 | Da dau; nguoi dung xac nhan truc Z hoat dong sau khi thay A4988 | Noi den Z.DIR |
| HOME truc X | 11 | Da kiem tra input, interrupt, stop va back-off | D dung khi active; A lui ra ve RELEASED |
| HOME truc Y | 12 | Da kiem tra logic va interrupt | Firmware test nhan dung cong tac tren Serial |
| HOME truc Z | 13 | Da kiem tra logic va interrupt | Firmware test nhan dung cong tac tren Serial |
| Signal servo kep MG90S | 14 | Da them trong firmware; nguoi dung bao servo chua chuyen dong | PWM 50 Hz, goc phan mem 5-100; can xac nhan day signal va nguon |
| RGB LED tren board | 48 | Dang dung | Giu nguyen theo `RGB_PIN` hien tai |
| Serial | USB/USB-UART cua board | Dang dung | 115200 baud; khong gan GPIO dieu khien truc vao chan USB dang dung |

ENABLE GPIO 6 la phuong an dung chung: khi active LOW, ca ba driver duoc enable neu cac chan EN duoc noi chung. Xac nhan shield co EN chung va phu hop dien ap muc logic truoc khi dung. Neu can bat/tat rieng tung truc, can danh rieng them GPIO va cap nhat so do truoc khi lap trinh.

Che do 2D khoa Z phu thuoc vao EN chung hoat dong: firmware tu choi lenh Z va bat EN de giu goc yaw, nhung EN chung cung cap dong cho driver X/Y. Day la giu mo-men stepper, khong phai phanh co khi; neu EN Z khong duoc noi chung, firmware khong the bao dam Z dung yen khi chay X/Y.

## Dau cong tac home de xuat

Moi cong tac la mot tiep diem doc lap, khong dua dien ap 5 V vao ESP32-S3.

**Uu tien cong tac NC (normally closed) neu loai cong tac va cach dau cho phep:**

- GPIO HOME noi vao COM.
- GND noi vao NC.
- Cau hinh input pull-up 3.3 V.
- Khi binh thuong, GPIO duoc keo LOW; khi cong tac bi nhan hoac day bi dut, mach mo va GPIO len HIGH.
- Phan mem phai phan biet va bao loi khi cong tac dang active luc bat dau; khong tu dong homing tiep khi trang thai bat thuong.

Neu dung NO, noi COM vao GPIO va NO vao GND voi input pull-up; khi nhan cong tac, GPIO xuong LOW. Phai cap nhat logic active theo loai tiep diem thuc te.

Khong noi nguon ngoai vao chan HOME. Neu day dai/chiu nhieu dien, can danh gia dien tro keo, loc nhieu va bao ve dau vao thay vi chi dua vao pull-up noi.

## Nguyen tac noi driver

- Moi driver can nhan STEP va DIR rieng cua truc tuong ung.
- ENABLE co the dung chung chi khi shield/driver co dau vao EN tuong thich va firmware dung logic active LOW nhu hien tai.
- GND ESP32-S3 va GND logic driver phai chung. Nguon dong co VMOT tach rieng theo thong so driver/motor.
- GPIO 14 chi la tin hieu dieu khien servo; cap MG90S bang nguon 5 V rieng du dong (khuyen nghi nguon 5 V >= 1 A), va noi chung GND nguon servo voi ESP32-S3. Khong cap servo tu GPIO hoac chan 3V3.
- Thu servo lan dau khi chua gan co cau kep; PWM mac dinh 500-2500 us, goc phan mem gioi han 5-100. Servo di chuyen tung buoc 6 do moi 20 ms. Neu servo cham co khi o hai dau, dieu chinh `GRIPPER_SERVO_MIN_PULSE_US` va `GRIPPER_SERVO_MAX_PULSE_US` trong `include/config.h`.
- Nguoi dung hien dung nguon 5 V rieng nhung bao MG90S khong chuyen dong. Chua xac nhan GPIO 14 da noi dung day signal; dong status goc trong firmware khong phai encoder/feedback. Khong danh dau dau day servo la da kiem tra cho den khi test chuyen dong thanh cong.
- Khong cap nguon motor vao ESP32-S3; khong noi buck 5 V vao GPIO hoac chan 3V3.
- Xac nhan muc HIGH 3.3 V cua ESP32-S3 duoc driver chap nhan. Neu khong chac, xac minh theo tai lieu module driver va dung chuyen muc logic phu hop.
- Tat tat ca nguon truoc khi cam/rut motor, driver, jumper vi buoc hoac day cong tac.

## GPIO can tranh trong phuong an nay

Khong chon lai GPIO dang dung cho USB/USB-UART, boot strapping, Flash/PSRAM, RGB LED hoac ngoai vi tren board. Dac biet khong thay GPIO 48 hien tai cua RGB LED; tranh GPIO 19/20 neu board dung USB native va tranh cac chan boot/console theo pinout chinh xac cua board.

## Danh sach can xac nhan truoc khi dau day

- [ ] Dung model va pinout board ESP32-S3; cac GPIO 7-13 co duoc dua ra va khong bi mach board su dung.
- [ ] CNC shield co cac dau vao STEP/DIR/EN nao; xac nhan duong noi tu GPIO ESP32-S3 den tung driver.
- [ ] ENABLE chung active LOW co phu hop voi ca ba module driver.
- [ ] Loai NO/NC, cach dau COM, va trang thai logic active cua tung cong tac.
- [ ] Driver, dien ap logic/VMOT, dong gioi han, vi buoc va tuong thich logic 3.3 V.
- [ ] Cac truc co cung ty so truyen hay can he so buoc/vi tri rieng.

Khong coi bang chan de xuat la huong dan cam day cuoi cung cho den khi cac muc tren duoc doi chieu tren phan cung thuc te.
