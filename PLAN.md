# Plan dieu khien canh tay robot 3 truc

## Muc tieu

Phat trien firmware cho ESP32-S3 dieu khien canh tay 3 truc X/Y/Z, moi truc dung mot dong co NEMA 17 va mot driver step/dir. Moi truc co mot cong tac hanh trinh dung lam moc home. Giai doan dau dieu khien bang ban phim qua Serial Monitor, tiep tuc su dung PlatformIO va cau hinh project hien tai neu khong co yeu cau thay doi.

Tai lieu chan GPIO chi tiet: [PIN_ASSIGNMENTS.md](./PIN_ASSIGNMENTS.md).

## Trang thai hien tai

- Da dau va kiem tra logic/ngat cua ba cong tac HOME X/Y/Z.
- Da nap firmware jog X len COM13; D/DIR HIGH duoc xac nhan la huong ve cong tac HOME X.
- Nguoi dung xac nhan D dung X an toan khi HOME X active; A back-off lam cong tac tro lai RELEASED (LOW); jog X khong lam Y/Z chuyen dong.
- Homing X da duoc kiem chung truoc khi doi jumper: seek/position 250 xung va back-off/re-approach 10 xung o full-step.
- Log heartbeat, thong tin boot va dong IRQ tho da duoc bo; chi con log su kien cong tac va chuyen dong. Lenh `?` in trang thai khi duoc goi.
- Firmware homing X va log gon da build va nap thanh cong len COM13. Nguoi dung da chay HOME X thanh cong: tim cong tac, back-off, tiep can lai, dat vi tri 0; cong tac X dang active tai moc home.
- Da xac nhan K/DIR LOW dua Y ve home va cong tac dung chuyen dong.
- Firmware chan K tai HOME Y va cho phep I back-off da duoc xac nhan tren phan cung.
- Nguoi dung xac nhan gioi han Y truoc khi doi jumper la 40 lan I x 5 full-step = 200 xung tu home.
- Sau khi chuyen tu full-step sang 1/16, firmware cu homing X/Y that bai vi seek cap van 250/200 xung. Source da cap nhat theo he so 16: X=4000 va Y=3200 cho seek/position, back-off/re-approach 160 xung; gioi han xung moi tuong duong hanh trinh vat ly cu.
- Nguoi dung xac nhan ca ba truc X/Y/Z hoat dong; chieu HOME Z DIR HIGH (back-off DIR LOW) duoc giu nguyen. Da tim thay ban firmware cu jog C/V khong cap nhat bo dem Z, co the lam vi tri phan mem lech sau jog; source hien tai gioi han jog 0-180 do va cap nhat tung xung. Neu cong tac HOME Z kich hoat trong mot chuyen dong binh thuong, source hien tai dung chuyen dong va danh dau Z chua HOME, khong tu dat bo dem ve 0. Can nap firmware hien tai va HOME Z lai sau bat ky jog nao bang firmware cu. Goc HOME la 0 do, gioi han phan mem 0-180 do va toi da 7200 xung tai 40 xung/do.
- Nguoi dung bao Z nhich ca hai chieu nhung rung/khong muot. Da do cuon motor Z thanh hai cap 1-2 va 3-4. Doi chieu xac nhan module A4988 Z cu bi loi; sau khi thay A4988 moi, nguoi dung xac nhan Z hoat dong tot va coi phan jog Z da xong. Ban jog Z 5-20 xung moi lenh da build va nap COM13.
- Ngay 2026-11-26, thoi gian xung jog/home/Cartesian duoc giam mot nua (toc do danh dinh 2x) va firmware duoc nap COM13 luc 22:37. Chua co xac nhan chay co khi sau thay doi toc do; thu hanh trinh ngan, san sang dung truoc khi tang tai.
- Servo MG90S da co dieu khien PWM GPIO14, 50 Hz, goc 5-100 do, ramp 6 do/20 ms; giao dien va Serial dung chung lenh dat goc. Nguoi dung bao servo khong chuyen dong sau khi nap; da bao nguon 5 V rieng, nhung chua xac nhan day signal hoac phan hoi `G 100`. Dong status goc chi la gia tri software, khong phai feedback; servo chua duoc commission.
- Nguoi dung xac nhan bo truyen X/Y dung banh 90/20 rang va da lap jumper 1/16 cho cac driver. Theo motor 200 buoc/vong, day la 40 xung/do o dau ra; can xac nhan lai gioi han hanh trinh sau khi doi vi buoc.
- So do Cartesian 2D `P <R_mm> <H_mm>` dung co cau hinh binh hanh dong truc tai A: X dieu khien AD=137 mm, Y dieu khien AB=36 mm; BC=137 mm, CD=36 mm; DE=137 mm song song AB; offset dau cong tac=42 mm. A la truc co dinh, cao 110 mm so voi san; H duoc tinh tu tam A; B/D quay quanh A; huong duong tren giao dien hien thi tay may vuon sang phai. Trong hinh binh hanh ly tuong, E=A+AD+DE. Moi muc tieu/buoc Cartesian bi rang buoc boi hinh hoc, goc AD-AB 35-145 do, mat san H=-110 mm va R>=110 mm khi H<0; cac khau co cau phai o tren san, tip dau gap duoc phep cham san. Cong tac HOME van uu tien khi chay ve moc; gioi han seek trong homing chi la timeout hanh trinh de phat hien loi cong tac/day, khong phai gioi han van hanh.
- Cap nhat hieu chinh X: nguoi dung xac nhan jog A 18 lan, moi lan 100 xung, tong 1800 xung tu HOME den khau X thang dung. Voi he so 40 xung/do, do lech la 45 do; offset X duoc cap nhat tu -10 thanh +15 do, nen goc HOME trong mo hinh = -60 + 15 = -45 do tu phuong thang dung (135 do neu do tu phuong ngang). Da dong bo gia tri trong `include/config.h` va `web/arm_control.html`. Day la phep hieu chinh dua tren so xung uoc tinh (khong encoder); can nap firmware va kiem tra lai vi tri thuc te. Chua co xac nhan build/upload cho thay doi nay.
- Sau khi doi sang vi buoc 1/16, nguoi dung da bao HOME thanh cong ca X va Y voi gioi han X=4000/Y=3200 va back-off/re-approach 160 xung. Firmware bao `DA HOME` va vi tri 0 xung. Sau do nguoi dung xac nhan ca ba truc hoat dong; chua co ket qua kiem thu rieng cho homing/gioi han Z sau lan nap firmware tang toc.
- Giao dien keo tha `web/arm_control.html` da duoc mo qua HTTP tren cong 8080; nguoi dung xac nhan tay may hien thi/hoat dong sau khi HOME X/Y. Trang lay goc tu so xung X/Y trong status, chi hien thi vi tri that khi ca hai truc da `DA HOME`; `HOME X ACTIVE` chi la trang thai cong tac, khong dong nghia homing thanh cong.
- Chua co xac nhan ro rang rang tha muc tieu tren giao dien da lam motor di chuyen thanh cong bang lenh `P`; can thu mot muc tieu rat ngan, co giam sat co khi, truoc khi coi Cartesian la da commission. Giao dien khong thay the nut dung khan cap vat ly.
- Da them mo phong vung quet 3D trong `web/arm_control.html`: toa do X/Y nam ngang, Z la do cao tu tam truc A; dong co Z la yaw tu 0 den 180 do. Vung xanh duoc lay mau tu vung R/H an toan theo yaw, nen chi la mot cung khong gian.
- Firmware ho tro `2` khoa phan mem Z de dieu khien 2D sau khi HOME X/Y (khong can HOME Z) va `3` mo Z cho 3D. Che do 2D tu choi lenh/jog/HOME Z va bat EN chung de giu Z tai vi tri hien tai; EN chung co the enable ca X/Y va khong tao khoa co khi.
- Chuyen dong 2D kiem tra toan bo noi suy khop truoc khi phat xung. Neu duong truc tiep bi chan, firmware tim duong vong tren luoi R/H 5 mm, kiem tra tung doan theo tung xung, in waypoint va chay neu tim thay.
- Chuyen dong 3D kiem tra duong XYZ truc tiep truoc khi phat xung. Neu bi chan, firmware dung bo tim R/H 2D de tim duong vong tai yaw hien tai, sau do quay yaw tai dich; cac doan duoc tien kiem tra. Cach nay dung gia dinh mo hinh an toan R/H doc lap voi yaw; chua xu ly vat can ben ngoai hoac toi uu duong di. Da build thanh cong, chua nap va chua thu tren co khi.
- Lenh 3D `P <X_mm> <Y_mm> <Z_mm>` chuyen doi XY ngang thanh R/yaw, noi suy duong XYZ voi mau toi da 2 mm va phat xung phoi hop X/Y/Z. Moi diem noi suy va moi buoc dong co duoc kiem tra rang buoc hinh hoc, san, R toi thieu va goc yaw.
- Firmware va giao dien da build/kiem tra cu phap; chua nap hay commissioning chuyen dong 3D tren phan cung. Chua xac nhan huong yaw duong theo quy uoc +X sang +Y; phai thu doan ngan, toc do thap, co giam sat va nut dung san sang. Mo-men khoa Z mat khi tat nguon; vi tri van la uoc tinh vong ho, khong co encoder.

## Pham vi va gia dinh

- Ba cong tac la cong tac home, moi truc mot cong tac; khong co cong tac hanh trinh vat ly o dau con lai.
- Gioi han phia xa duoc dat bang gioi han phan mem sau khi do hanh trinh an toan.
- Co cau truyen X/Y dung banh 90/20 rang, vi buoc da duoc nguoi dung dat 1/16. Phep tinh hien tai dung gia dinh motor 1.8 do, 200 buoc/vong.
- Firmware khong co encoder, nen vi tri la vi tri uoc tinh tu so xung da phat. Mat dien, truot/co khi, hoac hut buoc co the lam sai vi tri; can home lai.
- Chua mac dinh co dong tac chay tu dong khi khoi dong. Driver va truc phai o trang thai an toan cho den khi co lenh.

## Nguyen tac an toan va kien truc

- Kiem tra nguon, cuc tinh, mass chung, dong gioi han driver, vi buoc va dau noi truoc khi cap dien.
- Khong rut/cam dong co, driver hoac jumper khi dang cap nguon. Khong dua 5 V vao GPIO ESP32-S3.
- Xac nhan muc logic STEP/DIR va tuong thich driver voi tin hieu 3.3 V.
- ISR chi ghi nhan su kien cong tac (co/bo dem thoi diem); khong in Serial, delay, hoac phat chuoi xung trong ISR.
- Xu ly chong doi va cap nhat trang thai trong vong lap chinh. Cong tac dang bi kich hoat, loi homing, timeout, hoac vuot gioi han phai dua truc vao trang thai loi an toan.
- Trong homing va kiem thu ban dau, chi chay mot truc moi lan. Chi ghep cac truc sau khi da kiem tra rieng tung truc.
- To chuc phat xung sao cho khong chan viec doc Serial va xu ly cong tac. Chuyen dong dong bo ba truc can bo lap lich xung va tang/giam toc, khong dung vong lap delay chan lau.

## Cac giai doan

### Giai doan 0 - Kiem ke phan cung va chot cau hinh

1. Doi chieu [PIN_ASSIGNMENTS.md](./PIN_ASSIGNMENTS.md) voi dung model ESP32-S3, CNC shield va cach noi day thuc te.
2. Xac nhan moi driver co STEP/DIR rieng; xac nhan EN dang dung chung hay tach rieng.
3. Ghi lai loai cong tac (COM/NO/NC), cach dau, dien ap nguon, dong driver, vi buoc, goc buoc motor va ty so truyen X/Y/Z.
4. Do thong mach va kiem tra dien ap nguon truoc khi cap vao mach.

**Dat khi:** so do day da duoc doi chieu tren phan cung; khong co GPIO nao dang bi shield, LED, USB hoac thiet bi khac su dung trung.

### Giai doan 1 - Hoan thien dieu khien mot truc X

1. Bao toan cach dieu khien X dang co; kiem tra lai STEP, DIR, ENABLE va trang thai driver sau reset.
2. Bo sung jog co toc do thap va so xung co the dieu chinh.
3. Xac dinh chieu duong, chieu am va so xung tren mot vong motor; khong mac dinh mot vong dau ra bang 200 xung neu co vi buoc/hop so.
4. Thu khong tai truoc, sau do thu voi tai nhe; ghi lai toc do va gioi han van hanh on dinh.

**Dat khi:** X chay dung ca hai chieu, dung khi het so xung, khong reset ESP32 va khong lam driver qua dong/qua nhiet.

### Giai doan 2 - Them Y va Z, van thu tung truc

1. Them chan STEP/DIR cho Y va Z theo so do GPIO da duyet.
2. Mo rong lenh jog de chi chon mot truc moi lan.
3. Kiem tra tung truc theo thu tu X, Y, Z; xac nhan lenh cho mot truc khong lam truc khac chuyen dong.
4. Chot chieu co hoc va ty so truyen rieng cho tung truc.

**Dat khi:** ca ba truc co the jog doc lap va du lieu cau hinh moi truc duoc ghi ro.

### Giai doan 3 - Kiem tra ba cong tac home

1. Doc trang thai tung cong tac rieng khi nha va khi bam; in trang thai de kiem tra khi commissioning.
2. Thu ngat theo chuyen doi logic; xac nhan dung GPIO va dung cong tac.
3. Xu ly chong doi bang cach xac nhan trang thai on dinh trong vong lap chinh.
4. Thu truong hop cong tac bi giu, bi bam ngay luc bat dau, va day tin hieu bi dut.

**Dat khi:** moi cong tac chi tac dong den dung truc; khong co ISR thuc hien Serial hay delay; loi dau vao duoc bao ro.

### Giai doan 4 - Homing tung truc

Thuc hien rieng cho X, Y, roi Z:

1. Chi cho phep homing khi khu vuc chuyen dong thong thoang va toc do homing dang o muc thap.
2. Neu cong tac dang active luc bat dau, bao loi hoac yeu cau thao tac phuc hoi an toan; khong tu dong chay sau cong tac.
3. Chay ve huong home den khi cong tac active; co timeout/so buoc toi da.
4. Dung truc, lui ra khoi cong tac mot khoang nho, sau do tiep can lai cham de lap lai moc.
5. Dat vi tri dem ve goc X=0, Y=0 hoac Z=0 va bao ket qua.

**Dat khi:** homing lap lai duoc, dung truc, co timeout khi khong gap cong tac, va khong tiep tuc chuyen dong neu trang thai loi.

### Giai doan 5 - Gioi han phan mem va lenh vi tri mot truc

1. Sau khi home, cho phep nhap/jog vi tri theo don vi thong nhat (goc hoac mm).
2. Hieu chinh so buoc tren don vi theo vi buoc, goc buoc motor, ty so banh rang/day truyen va kich thuoc co cau.
3. Dat gioi han min/max phan mem theo hanh trinh do duoc; khong cho phep lenh vuot gioi han.
4. Neu chua home, hoac da co loi/mat dong bo, tu choi lenh vi tri va yeu cau home lai.

**Dat khi:** lenh hop le di dung huong/dung khoang; lenh vuot gioi han bi tu choi ro rang. Luu y gioi han phan mem khong thay the cong tac bao ve vat ly.

### Giai doan 6 - Phoi hop hai truc roi ba truc

1. Thu chuyen dong tuan tu giua cac truc khi da home va da dat gioi han.
2. Them lenh chay dong thoi cho hai truc, sau do ba truc.
3. Tao bo phat xung khong chan, tinh thoi diem xung theo quang duong moi truc, va them tang/giam toc.
4. Khong cho lenh moi xung dot voi chuyen dong dang chay; quy dinh lenh dung va xu ly loi.
5. Kiem tra cac kich ban gan gioi han va khi mot cong tac home bi kich hoat bat thuong.

**Dat khi:** cac truc ket thuc dung muc tieu theo sai so da xac dinh, chuyen dong em, khong bo qua cong tac/heartbeat va khong vuot gioi han phan mem.

### Giai doan 7 - Ban phim, thong bao va kiem thu tong

1. Giu Serial Monitor 115200 baud va bo phim hien tai neu khong xung dot.
2. Them lenh chon truc, jog, home tung truc/home ca bo, dung, xem trang thai va dat vi tri.
3. Hien thi ro truc dang chay, trang thai home, vi tri uoc tinh, toc do va ma loi.
4. Kiem thu tu khong tai, toc do thap, hanh trinh ngan; tang dan sau khi kiem tra co khi va dong driver.
5. Cap nhat tai lieu voi so do dau day thuc te va ket qua commissioning.

**Dat khi:** cac lenh va ket qua kiem thu co the lap lai; firmware bao loi thay vi tiep tuc trong trang thai khong an toan.

## Thu tu commissioning du kien

1. Tat nguon khi kiem tra/doi day; xac nhan nguon va dong driver.
2. Cap nguon logic va kiem tra Serial, GPIO va trang thai cong tac.
3. Test mot driver/motor X o toc do thap.
4. Them Y, Z va thu jog rieng tung truc.
5. Test cong tac; sau do homing rieng tung truc.
6. Cai gioi han phan mem va thu chuyen dong mot truc.
7. Thu hai truc, roi ba truc dong thoi.
8. Kiem tra dung khan cap, mat cong tac, timeout va khoi dong lai.

Khong nap/thu firmware moi hoac cho motor chay tu dong neu chua co xac nhan rieng cua nguoi dung.
