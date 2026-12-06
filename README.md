# ESP32-S3 First Project

## 1. Gioi thieu

Project Arduino cho bo ESP32-S3 N16R8. RGB LED tren GPIO 48 nhap nhay; Serial chi in su kien cong tac home va ket qua dieu khien/chuyen dong, khong in heartbeat hay thong tin khoi dong.

Project khong dieu khien GPIO chua xac dinh, khong dung partition tuy chinh va khong tu dong xoa Flash hay nap firmware.

## 2. Thong tin phan cung

- Vi dieu khien: ESP32-S3
- Flash: 16 MB
- PSRAM: 8 MB OPI
- Ket noi: USB-C
- Framework: Arduino
- Serial Monitor: 115200 baud
- Toc do upload ban dau: 460800 baud

## 3. Cau truc thu muc

```text
ESP32S3_First_Project/
├── platformio.ini
├── build_upload.bat
├── include/
│   └── config.h
├── src/
│   └── main.cpp
├── lib/
├── README.md
├── PLAN.md
└── PIN_ASSIGNMENTS.md
```

Ke hoach dieu khien canh tay 3 truc va so do GPIO de xuat duoc ghi trong [PLAN.md](./PLAN.md) va [PIN_ASSIGNMENTS.md](./PIN_ASSIGNMENTS.md). So do GPIO trong tai lieu la de xuat, chua duoc xac nhan dau noi phan cung.

## 4. Mo project trong VS Code

1. Mo VS Code.
2. Mo thu muc `ESP32S3_First_Project`.
3. Xac nhan cai dat extension PlatformIO IDE.
4. PlatformIO se tu dong nhan project thong qua file `platformio.ini`.

## 5. Bien dich

Mo terminal trong thu muc project, chay:

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe" run
```

Hoac trong PlatformIO IDE chon nut **Build**.

## 6. Xac dinh cong COM

Ket noi bo mach bang USB-C, sau do mo Device Manager va xem muc **Ports (COM & LPT)**. Ghi lai ten cong COM, vi du `COM5`.

Neu bo khong xuat hien, thu mot trong cac thao tac sau:

- Nhan giu BOOT va nhan RESET, sau do tha RESET roi tha BOOT neu bo yeu cau che do boot.
- Thu day USB-C du lieu khac.
- Cai driver USB-UART neu Windows yeu cau.

## 7. Nap chuong trinh

Sau khi da xac nhan bo mach va cong COM:

Chay script build va upload (COM13 mac dinh):

```powershell
.\build_upload.bat
```

Neu bo mach dang dung cong COM khac, truyen cong COM lam tham so:

```powershell
.\build_upload.bat COM5
```

Script se dung ngay neu build that bai va chi nap khi build thanh cong. Script dung duong dan PlatformIO mac dinh trong thu muc nguoi dung Windows.

Hoac upload thu cong:

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe" run --target upload
```

Lenh nay khong tu dong duoc thuc hien boi project dau tien; nguoi dung phai tu dong y va chay lenh.

Neu PlatformIO khong tu phat hien port, co the chi dinh:

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe" run --target upload --upload-port COM5
```

Khong chon chuc nang erase flash trong buoc nay.

## 8. Mo Serial Monitor

Sau khi nap xong:

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe" device monitor --port COM5 --baud 115200
```

Hoac chon **Serial Monitor** trong PlatformIO IDE voi toc do 115200 baud.

## 9. Log Serial

Serial Monitor chay o 115200 baud. Khi cong tac doi trang thai on dinh, firmware in `HOME X ACTIVE` hoac `HOME X RELEASED` (tuong tu cho Y/Z). Log IRQ tho va heartbeat da duoc bo; RGB LED GPIO 48 van nhap nhay moi 500 ms.

## 10. Dieu khien driver stepper X-axis qua CNC Shield

### Kiem tra cong tac home

Ban firmware kiem tra cong tac dung GPIO 11/12/13 cho HOME X/Y/Z voi tiep diem NC va `INPUT_PULLUP`. Nguoi dung da xac nhan ca ba cong tac tren phan cung. Khi cong tac doi trang thai on dinh, Serial in `HOME X ACTIVE` hoac `HOME X RELEASED` (tuong tu Y/Z). Bam `?` de in trang thai hien tai; khong con log IRQ tho.

Ban kiem tra cho phep jog rieng truc X. `A` lui khoi home (DIR LOW), `D` tien ve home (DIR HIGH); D bi chan khi HOME X active. Jog X da duoc xac nhan khong lam Y/Z chuyen dong, cong tac dung X an toan va A back-off dua cong tac ve `RELEASED`.

Firmware homing X va log gon da build va nap thanh cong len COM13 ngay 2026-11-24. Nguoi dung da chay `H` thanh cong tren phan cung: tim cong tac, back-off, tiep can lai va dat vi tri X = 0; cong tac X bao ACTIVE tai moc home. Lich su ban commissioning ban dau jog 5 xung moi lenh; cau hinh jog X hien tai duoc ghi o muc dieu khien truc ben duoi.

`H` homing rieng truc X. Cac gioi han 250 xung seek/position, back-off/re-approach 10 xung da duoc kiem chung truoc khi doi jumper tu full-step sang 1/16. Source hien tai scale cac gioi han nay len 4000 seek/position va 160 back-off/re-approach de giu cung hanh trinh vat ly. Cau hinh homing hien tai ramp nua chu ky tu 1000 us xuong 500 us (nhanh gap doi ban truoc). Neu khong gap cong tac trong gioi han moi, dung va kiem tra thay vi tiep tuc tang gioi han.

Da xac nhan `K`/DIR LOW dua Y ve home va cong tac dung chuyen dong. Gioi han Y 200 xung seek/position va back-off/re-approach 10 xung da duoc kiem chung truoc khi doi sang 1/16. Source hien tai scale thanh 3200 seek/position va 160 back-off/re-approach, giu cung hanh trinh vat ly cu; toc do homing ramp 1000–500 us nua chu ky.

Nguoi dung xac nhan ca ba truc X/Y/Z hoat dong. Truc Z dat goc HOME 0 do, gioi han phan mem 0-180 do (toi da 7200 xung tai 40 xung/do); chieu HOME da xac nhan la DIR HIGH, back-off la DIR LOW. Lenh `C` jog DIR LOW va `V` jog DIR HIGH, mac dinh 5 xung moi lenh, co the dieu chinh 5-20 xung. Ban firmware cu cho jog C/V chay nhung khong cap nhat bo dem Z, khien vi tri phan mem lech sau khi jog; source hien tai chi cho jog sau HOME, cap nhat tung xung va gioi han trong 0-180 do. Neu cong tac HOME Z kich hoat trong mot chuyen dong binh thuong, firmware dung chuyen dong va danh dau Z chua HOME; khong tu dat bo dem ve 0, vi chi quy trinh HOME moi xac lap lai moc. Can nap firmware hien tai va HOME Z lai sau bat ky jog nao bang firmware cu. Ngay 2026-11-26, thoi gian xung jog/home/Cartesian duoc giam mot nua de tang toc do danh dinh len 2x; firmware duoc build va nap COM13. Chua co xac nhan phan cung sau thay doi toc do nay.

EN GPIO 6 dung chung co the enable ca ba driver khi jog/home X; chi cap nguon motor sau khi da chinh gioi han dong tung driver va co cau duoc giu an toan.

Code mau dung truc X tren CNC Shield voi cac chan ESP32-S3 sau:

| Chuc nang | Chan ESP32-S3 |
|---|---|
| STEP | GPIO 4 |
| DIR | GPIO 5 |
| ENABLE (active LOW) | GPIO 6 |

Khi truc X dai dien cho mot motor trong mot bo nhieu motor, chan STEP/DIR/ENABLE tren shield phai thuoc hang X va dung driver `A4988`, `DRV8825`, `TMC2208` hoac `TMC2209` phu hop; dong driver can duoc cai dat theo thong so motor.

### Dau day

1. Nguon dong co: noi nguon to ong vao V+/VMOT va GND cua CNC Shield, dung dien ap phu hop voi motor va gioi han A4988. Khong noi nguon motor vao ESP32-S3.
2. ESP32-S3 duoc cap nguon qua USB. Buck duoc chinh va do xac nhan 5 V truoc khi noi OUT+ vao VDD logic cua A4988; khong noi 5 V nay vao GPIO hay chan 3V3 cua ESP32-S3.
3. Noi chung GND giua ESP32-S3, buck, nguon motor va CNC Shield.
4. Noi `GPIO 4 -> X.STEP`, `GPIO 5 -> X.DIR`, `GPIO 6 -> X.EN`.
5. Noi hai cuon cua Nema 17 vao hai cap ngo ra motor tren shield.
6. ESP32-S3 dung muc logic 3.3 V; xac nhan module A4988 nhan muc HIGH 3.3 V khi VDD = 5 V. Neu khong chac hoac dieu khien khong on dinh, dung bo chuyen muc logic phu hop.
7. Tat nguon truoc khi doi day, jumper microstep hoac dieu chinh dong A4988. Khong rut/cam motor khi driver dang co dien.

Nema 17 4-day can do hop cuon bang dong ho van nang: hai day co cung mot cuon se co dien tro gan thap hon, hai cuon la hai cap tach biet. Tuy nhien nen theo tai lieu dong co neu co san vi tung dong co co ten, mau sac day khong phai quy uoc co dinh.

Trong firmware commissioning X/Y/Z hien tai, cac lenh jog rieng truc la `A/D` (X), `K/I` (Y), va `C/V` (Z). Jog X mac dinh 100 xung moi lan bam, tang/giam 25 xung bang `+`/`-`, gioi han toi da 500 xung (2.5 do moi lan bam o mac dinh, toi da 12.5 do). Jog Y/Z van mac dinh 5 xung; cac phim `+`/`-` dieu chinh kich thuoc jog chung trong gioi han 5-20 xung. Z phai HOME truoc khi jog va firmware chan tai moc 0/180 do. Khi hieu chinh HOME, dung kich thuoc nho gan moc de tranh di qua vi tri can can.

### Dieu khien Cartesian 2D/3D X/Y/Z (ban thu nghiem)

Firmware co hai che do chon bang `2` (2D, khoa Z) va `3` (3D, mo Z). Ca hai can HOME X/Y; chi che do 3D can HOME them Z:

- **2D:** giao dien hien mat phang R/H; lenh `P <R_mm> <H_mm>`. X va Y dieu khien co cau phang, yaw Z bi khoa tai goc hien tai. Firmware tu choi lenh/jog/HOME Z trong che do nay.
- **3D:** giao dien hien XYZ; lenh `P <X_mm> <Y_mm> <Z_mm>`. X/Y la toa do ngang trong he quy chieu gan truc A; Z la do cao tinh tu tam truc A (khong phai tu san). Dong co Z hien tai quay de theo yaw; yaw 0 do nam tren +X, tang theo chieu +Y va gioi han 0-180 do.
- Chuyen sang 2D bang `2` sau khi HOME X/Y; khong can HOME Z vi Z chi bi khoa tai vi tri hien tai. Bam `3` de mo khoa Z va quay lai 3D. `?` xem trang thai/che do; bam `Q` de dung chuyen dong.
- Truoc khi chay lenh 2D, firmware kiem tra toan bo duong noi suy trong khong gian khop. Neu duong truc tiep khong an toan, firmware tim duong vong tren luoi R/H buoc 5 mm, kiem tra moi doan theo tung xung, in cac waypoint tim duoc roi moi chay. Neu khong tim thay duong tren luoi nay, lenh bi tu choi va dong co khong chay. Luoi 5 mm co the khong tim thay mot hanh lang hep hon do phan giai nay.
- 3D kiem tra duong XYZ truc tiep theo buoc toi da 2 mm va kiem tra moi buoc khop truoc khi chay. Neu duong thang khong an toan, firmware tim duong R/H bang bo tim 2D, di chuyen theo duong nay tai yaw hien tai, sau do quay yaw tai diem dich. Toan bo cac doan R/H va doan quay Z duoc kiem tra truoc khi phat xung; neu khong tim thay duong thi tu choi lenh.
- Cach di duong vong 3D tren phu hop voi mo hinh hien tai vi cac rang buoc R/H khong phu thuoc yaw, va yaw chi bi gioi han 0-180 do. Duong vong khong nhat thiet ngan nhat hoac phoi hop dong thoi ca ba truc; mo hinh chua xet vat can ben ngoai hay va cham co khi theo yaw.
- Khi duong XYZ truc tiep an toan, firmware van noi suy truc tiep va phoi hop xung X/Y/Z. Day la bo dieu khien vong ho, chua co encoder hay tang/giam toc lien tuc giua cac doan.
- Vung xanh 3D la tap diem lay mau tu vung R/H an toan theo yaw 0-180 do, khong phai khoi cau day du. Cac toa do phia y am bi tu choi voi gioi han yaw hien tai.

So do Cartesian dung co cau hinh binh hanh dong truc tai A: X dieu khien AD=137 mm; Y dieu khien AB=36 mm; BC=137 mm, CD=36 mm; khau ra DE=137 mm song song AB; offset dau gap nam ngang=42 mm. A la truc co dinh; B/D quay quanh A va huong duong R tren giao dien vuon sang phai. Trong hinh binh hanh ly tuong, E=A+AD+DE. Tam truc A cao 110 mm so voi san; firmware chan cac tu the co duong tam khau co cau cat mat san (H < -110 mm), trong khi tip dau gap duoc phep cham san tai H=-110 mm. Khi H<0, R phai >=110 mm. Chuyen dong van bi rang buoc boi goc AD-AB 35-145 do. Gioi han seek xung trong homing van la timeout loi de tranh chay vo han neu hong cong tac/day, khong phai gioi han van hanh.

Gia tri hieu chinh X hien tai la offset +15 do: goc HOME trong mo hinh = -60 + 15 = -45 do tinh tu phuong thang dung (135 do neu hien thi goc tu phuong ngang). Nguoi dung da jog A 18 lan, moi lan 100 xung, tong 1800 xung; voi he so 40 xung/do, khoang tu HOME den khau AD thang dung la 45 do. Day la so xung uoc tinh cua firmware, khong co encoder; can xac nhan lai bang HOME va quan sat co khi sau khi nap firmware. HOME theo offset moi co ban kinh khoang 90.21 mm, trong gioi han hinh hoc toi thieu 90.00 mm. Truc Y chua hieu chinh. Neu sai lech thay doi theo hanh trinh, kiem tra ti so truyen, hut buoc va do ro co khi thay vi tiep tuc tang offset. Giao dien ve vi tri hien tai theo so xung sau khi dong bo trang thai.

Lenh Cartesian bi tu choi neu diem dich ngoai hinh hoc/goc 35-145 do, vi pham mat san, vi pham R>=110 mm khi H<0, vuot yaw 0-180 do hoac khong the bieu dien bo dem xung. Trong 2D, firmware thu tim duong vong R/H neu noi suy truc tiep khong an toan. Trong 3D, neu duong XYZ truc tiep bi chan, firmware giu yaw hien tai de di theo duong R/H an toan roi quay yaw tai dich. Cac rang buoc dung mo hinh duong tam khau co cau; chua thay the kiem tra va cham co khi thuc te. Cong tac HOME van dung de dung khi ve moc; gioi han seek trong homing la timeout hanh trinh de phat hien loi cong tac/day.

De kiem tra nhanh bo tim duong 2D sau khi nap firmware, HOME X/Y, chuyen sang 2D bang `2`, roi gui lan luot `P 202.6 -12.6` va `P 87.5 68.7` qua Serial Monitor. Theo mo hinh hien tai, diem thu hai nam trong vung toi duoc nhung duong noi suy truc tiep bi chan; firmware du kien in `Duong truc tiep khong an toan` va cac waypoint R/H truoc khi chay duong vong. Neu diem dau khong the dat do sai lech HOME/hieu chinh, dung thu nghiem va kiem tra lai vi tri thay vi tiep tuc lenh thu hai. Day la ca thu phan mem, khong thay the quy trinh thu co khi co giam sat.

De kiem tra nhanh bo tim duong 3D, HOME X/Y/Z, chuyen sang 3D bang `3`, roi gui `P 0 150 -50`. Tu vi tri HOME voi yaw 0 do, duong XYZ truc tiep di qua vung R/H khong hop le; firmware du kien in waypoint R/H, giu yaw hien tai trong luc di den R=150 mm H=-50 mm, sau do quay den yaw 90 do. Ket qua cuoi mong doi la `Cartesian 3D xong: X=0.0 Y=150.0 Z=-50.0 mm; yaw=90.0 do.` Chi thu tren co cau khong tai, co giam sat va san sang dung; log/mohinh khong bao dam va cham vat ly.

Khoa Z trong che do 2D la khoa phan mem (tu choi lenh lam quay Z), khong phai chot/phanh co khi. Z duoc giu tai vi tri hien tai, khong can biet goc HOME. Firmware bat EN GPIO 6 de giu Z; theo so do hien tai EN dung chung, viec nay cung enable cac driver X/Y va co the lam nong motor. Mo-men giu se mat khi tat nguon/mat dien. Khong coi khoa phan mem la dung khan cap hay khoa co khi. Sau reset, firmware khoi dong o che do 3D; can HOME X/Y truoc khi chay 2D.

### Giao dien keo dau tay may

Trang `web/arm_control.html` mo san mat phang R/H de xem va keo thu muc tieu 2D, ke ca khi chua ket noi. De chay motor o 2D, HOME X/Y va chuyen sang che do khoa Z; khong can HOME Z. Goc 3D mac dinh la isometric kieu orthographic de de danh gia hinh hoc; co cac goc dat san Isometric/Top/Front/Side. Trong 3D, chuot trai keo muc tieu X/Y tai cao do Z dang chon; chuot phai orbit, chuot giua hoac Shift+chuot trai pan, con lan zoom. Nhap XYZ de xem preview; chi gui lenh khi da ket noi va HOME ca ba truc. Dung nut che do de khoa/mo Z. Chieu yaw 0° = +X, yaw tang ve +Y la quy uoc phan mem, chua duoc xac nhan bang thu co khi. Sau khi nap, can thu mot doan ngan, toc do thap, khong tai nguy hiem va san sang dung truoc khi van hanh. Vi tri la uoc tinh theo xung, khong co encoder.

Chay tu thu muc project trong PowerShell:

```powershell
python -m http.server 8080 --bind 127.0.0.1 --directory .\web
```

Mo `http://127.0.0.1:8080/arm_control.html`, dong Serial Monitor khac, chon **Ket noi ESP32 qua USB**, chon COM13, bam doc trang thai va HOME X/Y rieng tung truc. Su dung HOME Z de dat moc 0 do; thanh truot Z cho phep 0-180 do. Thanh truot servo kep MG90S cho phep dat goc 5-100 do tren GPIO 14. Giao dien chi hien tay may va cho keo khi ca hai truc X/Y bao `DA HOME`; `HOME X ACTIVE` chi cho biet cong tac dang active, khong phai ket qua HOME thanh cong. Diem tha chi duoc gui neu nam trong vung hinh hoc va gioi han xung. Bam **Dung (Q)** gui lenh huy phan mem, khong thay the nut dung khan cap vat ly.

Servo MG90S nhan PWM 50 Hz tren GPIO 14 va duoc gioi han 5-100 do. Lenh goc duoc cap nhat theo buoc 6 do moi 20 ms (xap xi nua toc do danh dinh MG90S); toc do thuc te thay doi theo tai va dien ap. Noi day tin hieu servo vao GPIO 14, cap nguon servo bang nguon 5 V rieng du dong (khuyen nghi >= 1 A), va noi chung GND nguon servo voi GND ESP32-S3. Tuyet doi khong cap servo tu chan GPIO/3V3. Thu khi chua gan co cau kep; neu servo bi ep o hai dau, chinh `GRIPPER_SERVO_MIN_PULSE_US` va `GRIPPER_SERVO_MAX_PULSE_US` trong `include/config.h`.

### Thu nghiem qua Serial

Nap firmware roi mo Serial Monitor 115200 baud. Bam phim truc tiep, khong can nhan Enter:

```text
A       dich trai 10 xung
D       dich phai 10 xung
W       tang toc them 100 us (giam nua chu ky xung)
S       giam toc them 100 us (tang nua chu ky xung)
R       quay phai 1 vong o full-step
L       quay trai 1 vong o full-step
E       bat driver
X       tat driver
G <goc> dat goc servo kep MG90S (5-100 do), roi Enter
?       xem lai lenh
```

Code mac dinh bat dau o trang thai driver bi vo hieu hoa. A/D dich 10 xung moi lan bam; W/S doi toc do theo tung muc. R/L phat 200 xung, tuong ung 1 vong chi khi motor 1.8 do va driver dang full-step. Neu chon vi buoc bang jumper, can dieu chinh `FULL_STEPS_PER_REVOLUTION` trong `include/config.h` cho dung.

### Ket qua thu nghiem (2026-11-24)

**Phan cung**

- ESP32-S3 N16R8 cap nguon qua USB.
- Nema 17 duoc dieu khien qua CNC Shield va driver A4988.
- Nguon dong co cap vao duong VMOT; buck cap VDD logic A4988 (can do xac nhan dau ra 5 V truoc khi cap).
- GND cua ESP32-S3, buck va nguon dong co noi chung.
- Tinh hieu STEP/DIR/EN theo cau hinh firmware: GPIO 4/5/6.

**Phan mem va ket qua**

- Firmware Arduino/PlatformIO, Serial Monitor 115200 baud tren COM13.
- Da xac nhan motor quay duoc khi thu dieu khien qua Serial.
- Firmware dieu khien ban phim A/D/W/S/R/L da build va nap thanh cong len ESP32-S3. A/D dich 10 xung moi lan bam; W/S thay doi nua chu ky xung 100 us; R/L phat 200 xung.
- Toc do mac dinh la 800 us HIGH + 800 us LOW moi xung. Neu motor rung khi tang toc, bam S de tang thoi gian xung va giam toc. Firmware hien chua co tang toc/giam toc dan.
- R/L chi tuong ung mot vong khi motor 1.8 do va driver full-step; neu dung vi buoc, can chinh `FULL_STEPS_PER_REVOLUTION` theo cau hinh jumper.
- Da xac nhan motor quay voi ban Serial truoc do; can thu lai tung phim A/D/W/S/R/L sau khi nap ban phim de xac nhan hoat dong thuc te cua cac phim.

### Cap nhat phien lam viec (2026-11-26)

- Nguoi dung xac nhan ca ba truc X/Y/Z da hoat dong truoc khi thay doi toc do moi nhat.
- Toc do jog X/Y/Z da duoc dieu chinh de thu hieu chinh X: nua chu ky jog 1500/800 us; kich thuoc jog X ban dau 100 xung, buoc thay doi 25, toi da 500. Homing 1000/500 us, Cartesian X/Y 1000/500 us; goc Z dung nua chu ky home cruise 500 us. Day la cau hinh source; chua co log xac nhan firmware cau hinh nay da duoc nap.
- Servo MG90S duoc them tren GPIO 14, PWM 50 Hz, goc phan mem 5-100 do, ramp 6 do moi 20 ms; lenh Serial `G <goc>` va thanh truot web cung dieu khien servo.
- Sau khi nap firmware servo, nguoi dung bao servo khong chuyen dong va dang dung nguon 5 V rieng. Dong `Servo gripper: 69.0 do` chi la gia tri firmware ghi nho, khong phai phan hoi vi tri servo. Chua xac nhan day signal thuc te, ket qua Serial cua `G 100`, hay dau ra PWM; van de servo con mo.
- Servo khong duoc cap nhat toc do trong yeu cau tang toc X/Y/Z.

## 11. Xu ly loi thuong gap

- **UnknownBoard**: kiem tra lai ten board va ket noi Internet de PlatformIO tai espressif32 platform.
- **Failed to connect**: giu BOOT, nhan RESET, tha RESET roi tha BOOT va thu upload lai.
- **Access denied / COM dang ban**: dong Serial Monitor, Arduino IDE hoac ung dung dang mo cong COM.
- **PSRAM khong duoc phat hien**: kiem tra board co dung PSRAM OPI va bo nho da duoc cau hinh cho Arduino memory type `qio_opi`. Khong thay doi bootloader.
- **Flash size khong dung**: dung bang thong so board va xac minh phan cung truoc khi thay doi cau hinh.
