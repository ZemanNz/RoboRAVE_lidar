# Technická dokumentace robota LIDAR_SVICKY_27 (Kybernoid 27)

Tento dokument srozumitelně a dopodrobna vysvětluje, jak celý robot a jeho software v současné podobě fungují. Je napsaný tak, aby ses v něm kdykoli rychle zorientoval a dokázal bez zaváhání obhájit každý modul, pin, strukturu i rozhodnutí návrhu.

> **Stav repozitáře (větev `simulace`):**
> - Veškerá komunikace mezi dvěma ESP32 byla zjednodušena na **dvě pevné binární struktury** (`PrikazPacket` a `StavPacket`) po vzoru projektu *ESP-Demo-Box*.
> - Fyzický podvozek RBCX má zkalibrovaný externí gyroskop (**WHO_AM_I = 0x70 / MPU-6500 na I2C 100 kHz**), správnou polaritu motorů i rozteč kol (`225 mm`).
> - Krokový simulátor funguje jak na ESP32, tak zcela bez hardwaru v Pythonu (`--local`).

---

## 1. Celková architektura a rozdělení rolí

Robot používá **dvě desky ESP32**, přičemž každá má jediný jasný úkol. Díky tomu se časově náročné řízení motorů a čtení gyroskopu nikdy nehádá se zpracováním 360° laserového skenu ani s posíláním dat do počítače.

```mermaid
flowchart LR
    PC["PC / Notebook<br/>(sim_viz.py / lidar_viz.py)"] <-- "USB Serial (Serial)<br/>921 600 Bd · JSON / text" --> MASTER["LiDAR ESP32 (Master / Mozek)<br/>src/main.cpp"]
    LIDAR["LiDAR Waveshare D200<br/>(360° sken, ~6-10 Hz)"] -- "UART2 (Serial2)<br/>RX=13 · 230 400 Bd" --> MASTER
    MASTER <-- "UART1 (Serial1)<br/>RX=16, TX=17 · 460 800 Bd<br/>PrikazPacket / StavPacket" --> SLAVE["RBCX ESP32 (Slave / Driver)<br/>rbcx/src/main.cpp"]
    MPU["Externí MPU-6050/6500<br/>(WHO_AM_I = 0x70)"] <-- "I2C (Wire)<br/>SDA=21, SCL=22 · 100 kHz" --> SLAVE
    SLAVE <-- "Interní UART2 (STM32)<br/>koprocesor RBCX" --> STM["RBCX STM32"]
    STM --> MOT["Motor levý (M4) + pravý (M1)<br/>+ enkodéry"]
```

### Proč dvě ESP32 místo jednoho?
1. **Žádné kolize periferií:** Knihovna `RB3204-RBCX-library` sama zabírá interní `Serial2` (pro komunikaci s koprocesorem STM32) a několik hardwarových časovačů. Hlavní ESP32 díky tomu může mít `Serial2` vyhrazený čistě pro LiDAR D200.
2. **Jednoduchý mentální model:** RBCX je v podstatě jen „chytrý driver podvozku“. Neví nic o svíčkách, stěnách ani hřišti — umí jen: *„otoč se o X stupňů“*, *„jeď rovně o Y mm“*, *„zastav“* a *„průběžně posílej, kde jsi a co dělají tlačítka“*.
3. **Snadná údržba a testování:** Podvozek lze testovat samostatně tlačítky přímo na desce (`LEFT`, `UP`, `DOWN`), zatímco logiku detekce a mise lze ladit na stole nebo v simulátoru.

### Mechanická výhoda podvozku
Střed otáčení LiDARu D200 je umístěn **přímo nad středem osy hnacích kol**. Při otáčení robota na místě (`CMD_OTOC_O`) se tedy těžiště senzoru nikam neposouvá — celá okolní mapa se pouze čistě otočí o naměřený úhel `Δα`, což výrazně zjednodušuje výpočty souřadnic.

### Přehled hardwarového zapojení

| Část | Rozhraní / Piny | Parametry | Poznámka |
| :--- | :--- | :--- | :--- |
| **LiDAR ESP32 ↔ PC** | `Serial` (USB) | `921 600 Bd`, 8N1 | Přenos JSON rámců a textových příkazů (`TEST`, `SIM ...`) |
| **LiDAR D200 → ESP32** | `Serial2`, `RX=13`, `TX=10` | `230 400 Bd`, RX buffer `2048 B` | Surové 47bajtové pakety s hlavičkou `0x54 0x2C` |
| **LiDAR ESP32 ↔ RBCX** | `Serial1`, `RX=16`, `TX=17` | `460 800 Bd`, 8N1 | **Nutno křížit `TX17 ↔ RX16`** a spojit **`GND`** |
| **MPU-6050/6500 ↔ RBCX** | `Wire` (I2C), `SDA=21`, `SCL=22` | `100 kHz`, adresa `0x68` | Čip má `WHO_AM_I = 0x70`; na `400 kHz` vypadával |
| **RBCX levý motor** | `rb::MotorId::M4` | `POLARITY_SWITCH_LEFT = false` | Kolo `68,0 mm`, převod `1983,3` tiků/otáčku |
| **RBCX pravý motor** | `rb::MotorId::M1` | `POLARITY_SWITCH_RIGHT = true` | Kolo `68,3 mm`, rozteč kol `225,0 mm` |

---

## 2. Jak funguje obousměrná komunikace po UART1 (2 pevné struktury)

Komunikace mezi deskami je záměrně navržena **přesně stejně jednoduše jako v projektu `ESP-Demo-Box`**: místo textových příkazů (CSV řetězců s `snprintf`, `strchr`, `atoi`, `atof`) nebo složitých stavových protokolů běží po drátě **pouze dvě pevné binární struktury** definované v [robot_uart_protocol.h](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/src/robot_uart_protocol.h) (identická kopie je i v [rbcx/src/robot_uart_protocol.h](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/rbcx/src/robot_uart_protocol.h)).

### Rámec a ochrana proti chybám
Každý balík má pevný začátek, tělo struktury, 1bajtový kontrolní součet (XOR všech předchozích bajtů) a pevný koncový bajt `0xFE`:

```text
[ start (1 B) ] [ data struktury ... ] [ checksum = XOR (1 B) ] [ end = 0xFE (1 B) ]
```

- **`#pragma pack(push, 1)`** zakazuje kompilátoru vkládat neviditelné výplňové bajty (*padding*), takže rozložení v paměti obou ESP32 přesně odpovídá bajtům na drátě.
- **Rychlost:** Při `460 800 Bd` (cca 46 KB/s) trvá odeslání celého 20bajtového balíku méně než **0,45 ms**.
- **Odolnost vůči šumu:** Funkce `prectiPrikaz()` a `prectiStav()` zahazují všechny bajty, dokud nenarazí na správný `start` bajt (`0xAA` nebo `0x55`). Po načtení celé délky struktury zkontrolují `end == 0xFE` i shodu XOR `checksum`. Poškozený balík se tiše zahodí a robot nikdy nevykoná nesmyslný příkaz.

### Struktura 1: `PrikazPacket` (LiDAR ESP32 → RBCX, `0xAA … 0xFE`)

| Pole | Typ | Význam |
| :--- | :--- | :--- |
| `start` | `uint8_t` | Vždy `0xAA` (`START_PRIKAZ`) |
| `id` | `uint16_t` | Jedinečné číslo příkazu (zvyšuje se při každém odeslání) |
| `prikaz` | `uint8_t` | Položka z `enum Prikaz` (viz tabulka níže) |
| `uhel` | `float` | Úhel ve stupních (`+` doprava, `-` doleva) |
| `vzdalenostMm` | `float` | Vzdálenost v mm (`+` dopředu, `-` dozadu) |
| `rychlost` | `float` | Cílová rychlost motorů v `%` (typicky `20` pro otáčení, `40` pro jízdu) |
| `checksum` | `uint8_t` | XOR všech předchozích bajtů |
| `end` | `uint8_t` | Vždy `0xFE` |

**Podporované příkazy (`enum Prikaz`):**

| Příkaz | Kód | Kde se vykoná | Co RBCX udělá |
| :--- | :---: | :--- | :--- |
| `CMD_NIC` | `0` | — | Ignoruje se (prázdný paket) |
| `CMD_STOP` | `1` | **Ihned** v `taskUart` (Core 0) | Okamžitě nastaví `motionAbortFlag()`, vypne motory, smaže čekající příkaz a nastaví `hotovo = true` |
| `CMD_OTOC_O` | `2` | `loop()` → `provedPrikaz()` | Zavolá `turn_gyro(aktuálníÚhel + uhel, rychlost)` |
| `CMD_JED_MM` | `3` | `loop()` → `provedPrikaz()` | Zavolá `move_straight_gyro(vzdalenostMm, rychlost, aktuálníÚhel)` |
| `CMD_HASIT` | `4` | `loop()` → `provedPrikaz()` | Jemné kývání `±8°` kolem středu svíčky (připraveno pro doplnění větráku) |
| `CMD_NULUJ_UHEL` | `5` | **Ihned** v `taskUart` (Core 0) | Zavolá `gyroSetAngle(uhel)` — vynuluje nebo srovná globální úhel gyra |
| `CMD_KALIBRUJ` | `6` | `loop()` → `provedPrikaz()` | Zastaví motory a spustí `gyroRequestCalibration()` (čeká do dokončení) |

### Struktura 2: `StavPacket` (RBCX → LiDAR ESP32, `0x55 … 0xFE`)

RBCX odesílá `StavPacket` **automaticky každých `40 ms` (25 Hz)** z úlohy `taskUart` na jádře Core 0. Díky tomu nepotřebujeme žádné složité „handshake“ nebo „ping-pong“ zprávy — pokud chodí balíky, spojení je živé!

| Pole | Typ | Význam |
| :--- | :--- | :--- |
| `start` | `uint8_t` | Vždy `0x55` (`START_STAV`) |
| `posledniId` | `uint16_t` | ID posledního přijatého nebo právě dokončeného příkazu |
| `hotovo` | `bool` | `true` = příkaz `posledniId` je dokončen, RBCX čeká na další |
| `gyroOk` | `bool` | `true` = externí MPU-6050/6500 se našel a zkalibroval |
| `uhel` | `float` | Aktuální globální úhel z gyroskopu (`0°` až `360°`) |
| `ujetoMm` | `float` | Ujetá vzdálenost posledního / běžícího pohybu z enkodérů (mm) |
| `btnUp/Down/Left/Right` | `4× bool` | Okamžitý stav tlačítek na desce RBCX |
| `checksum` | `uint8_t` | XOR všech předchozích bajtů |
| `end` | `uint8_t` | Vždy `0xFE` |

### Jak vypadá typická výměna příkazu a potvrzení

```mermaid
sequenceDiagram
    participant E as LiDAR ESP32
    participant R as RBCX (Core 0 taskUart + loop)

    loop každých 40 ms
        R->>E: StavPacket (hotovo=true, uhel, ujetoMm, tlačítka)
    end
    E->>R: PrikazPacket (id=2, CMD_JED_MM, vzdalenostMm=1000, rychlost=40)
    Note over R: taskUart uloží příkaz,<br/>nastaví posledniId=2, hotovo=false
    R->>E: StavPacket (posledniId=2, hotovo=false, ujetoMm=320...)
    Note over R: loop() dokončí move_straight_gyro()<br/>nastaví hotovo=true
    R->>E: StavPacket (posledniId=2, hotovo=true, ujetoMm=1001)
    Note over E: cekejNaHotovo(2) vrátí true -> další krok!
```

Díky této logice může být `spustTest()` v [src/main.cpp](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/src/main.cpp) extrémně přehledný — doslova čitelný řádek po řádku:

```cpp
posliDoRbcx(CMD_NULUJ_UHEL, 0);
delay(50);
jedAPockej(1000, 40);     // 1) 1 metr rovně dopředu
delay(500);
otocAPockej(90, 20);      // 2) +90° doprava
delay(500);
otocAPockej(-180, 20);    // 3) -180° doleva
```

---

## 3. Jak funguje LiDAR D200, filtrace a detekce svíček/stěn

Celý řetězec zpracování skenu běží výhradně na hlavním ESP32:

```mermaid
flowchart LR
    RAW["Serial2 pakety<br/>(0x54 0x2C, 47 B)"] --> DRV["d200_driver.h<br/>12 bodů/paket, CRC8,<br/>převod na X, Y"]
    DRV --> FLT["filter_pipeline.h<br/>130..4000 mm, intenzita,<br/>blind spot, FoV"]
    FLT --> BOX["BoxDetector<br/>shluky svíček a stěn"]
    BOX --> MAP["StaticMapTracker<br/>stabilizace přes víc skenů"]
    MAP --> TGT["TargetDetail (max 4)<br/>svíčka, stěny, waypoint 38 cm"]
```

### A. Sběr bodů — [d200_driver.h](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/src/d200_driver.h)
- LiDAR D200 (jádro LD14P) posílá po `Serial2` (`230 400 Bd`) proud paketů dlouhých **47 bajtů** začínajících `0x54 0x2C`.
- Každý paket nese **12 měření** (vzdálenost v mm + intenzita odrazu `0–255`), počáteční úhel a koncový úhel (lineární interpolace mezi nimi).
- Driver ověřuje `CRC8` (chyby jen počítá, nepřerušuje stream u klonů) a převádí polární `(angle_deg, dist_mm)` na **pravotočivý souřadný systém robota**: osa **`X` doprava**, osa **`Y` dopředu**.
- Plná 360° otáčka se uzavře při přechodu úhlu přes `0°` (z `>280°` na `<80°`, minimálně 320 bodů, strop 620 bodů).

### B. Čištění bodů — [filter_pipeline.h](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/src/filter_pipeline.h)
Každý bod prochází 4 jednoduchými síty (nastavitelnými ve struktuře `FilterConfig`):
1. **Range clamp:** zahodí mrtvou zónu pod `130 mm` i daleké zdi místnosti nad `4000 mm`.
2. **Intenzita odrazu:** zahodí slabé šumové odrazy pod `min_intensity = 15`.
3. **Konstrukční maska (`blind_spot`):** volitelně vyřeže úhly, kde senzoru stíní vlastní sloupek robota.
4. **Omezení zorného pole (`fov_limited`):** volitelně omezí pohled jen na přední kužel (např. `180°`).

### C. Geometrická detekce a sledování v čase — [detector.h](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/src/detector.h)
Soutěžní pole Kybernoid 27 má rozměry **`2400 × 3500 mm`**, obsahuje až **4 svíčky** (černé válce Ø `50 mm` s bezpečnostním kruhem `400 mm`) chráněné bílými deskami šířky **`300 mm`** (0, 1 nebo 2 desky tvořící L-roh). Minimální rozestup mezi svíčkami je `800 mm`.

Detekce probíhá v několika na sebe navazujících vrstvách:
1. **`GeometryDetector`:** Nejprve vyhledá shluky odpovídající svíčkám (průměr `12–100 mm`, `2–24` bodů, odstup ≥ `800 mm`). Poté v okolí `100–380 mm` kolem každé svíčky prohledá zbylé body a proloží orientovanou úsečku stěny (poradí si i tehdy, když svíčka v ose pohledu stíní střed desky!). Ze zbytku bodů hledá volné stěny metodou *Split-and-Merge*.
2. **`BoxDetector`:** Sdružuje nalezené svíčky a jejich stěny do až 4 ohraničujících objektů (`BoundingBox`).
3. **`TargetExtractor`:** Pro každý objekt spočítá přesnou strukturu `TargetDetail`:
   - `type`: `TARGET_SOLO` (volná), `TARGET_WALL` (1 deska), nebo `TARGET_CORNER` (L-roh ze 2 desek),
   - `candle_x, candle_y`: odhadovaný střed svíčky v mm,
   - `walls[2]`: nalezené úsečky stěn v mm,
   - `waypoint_x, waypoint_y`: bezpečný **nájezdový bod `380 mm` před svíčkou** v otevřeném směru (kolmo od stěny, případně v ose otevřeného rohu),
   - `approach_dx, approach_dy`: jednotkový vektor směru od waypointu přímo ke svíčce.
4. **`StaticMapTracker`:** Porovnává živé detekce přes několik otáček za sebou (při min. 3 potvrzeních se cíl považuje za stabilní). Tím odstraňuje náhodné „duchy“ z jednoho šumového skenu. Na závěr v `getStaticTargets()` vrátí až 4 potvrzené cíle i navrhované pořadí hašení metodou nejbližšího souseda (*Nearest Neighbor*).

---

## 4. Jak funguje současná komunikace s PC **a zároveň** s RBCX

Hlavní ESP32 má **tři nezávislé hardwarové UART periferie** (`Serial`, `Serial1`, `Serial2`). Nejde tedy o žádné přepínání jednoho portu ani sdílení kabelu — všechny tři linky běží **hardwarově paralelně** pomocí vlastních RX/TX FIFO bufferů v čipu:

| Hardwarový UART | Připojené zařízení | Rychlost | Formát dat |
| :--- | :--- | :---: | :--- |
| **`Serial`** (UART0) | Notebook přes USB | `921 600 Bd` | Text / JSON (`{"sim":1,...}`, `{"log":"..."}`, příkazy `TEST`, `SIM ...`) |
| **`Serial2`** (UART2) | LiDAR D200 (`RX=13`, `TX=10`) | `230 400 Bd` | Binární pakety LD14P (`0x54 0x2C`, 47 B) |
| **`Serial1`** (UART1) | RBCX (`RX=16`, `TX=17`) | `460 800 Bd` | Binární struktury `PrikazPacket` / `StavPacket` |

Ve funkci `loop()` se žádná linka neblokuje:
1. `lidar.update(config)` vyčte všechny čekající bajty ze `Serial2` a pokud skončila celá 360° otáčka, přepočítá detekci.
2. `aktualizujStavRbcx()` vyčte všechny čekající `StavPacket`y ze `Serial1` (RBCX je posílá každých `40 ms`).
3. `obsluzPc()` přečte případný textový řádek z USB (`TEST` nebo `SIM ...`).
4. `sim.sendIfNeeded(Serial)` odešle stav do notebooku (při změně ihned, jinak 5× za sekundu).

*(Důležitá poznámka: původní vizualizér `lidar_viz.py` očekává JSON z `comm_protocol.h`, kdežto větev `simulace` posílá kompaktnější simulační JSON z `mission_sim.h` pro `sim_viz.py`. V budoucnu lze snadno přepnout nebo přidat přepínač, aby `Serial` uměl i surové body pro `lidar_viz.py`.)*

---

## 5. Jak funguje pohyb a externí gyroskop na RBCX

### A. Externí MPU-6050/6500 — [rbcx/src/gyro_mpu6050.h](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/rbcx/src/gyro_mpu6050.h)
Během oživování na skutečném robotovi jsme odhalili a vyřešili **tři reálné hardwarové problémy**:
1. **Neoriginální čip (`WHO_AM_I = 0x70`):** Knihovna `Adafruit_MPU6050` kontroluje přísně ID `0x68`, takže náš modul odmítala. Proto byl napsán vlastní **přímý I2C ovladač přes `Wire`**, který přečte 6 bajtů přímo z registru `0x43` (při rozsahu `±2000 °/s` je citlivost `16.4 LSB/(°/s)` a DLPF filtr ~`20 Hz`).
2. **Rychlost I2C sběrnice:** Na `400 kHz` komunikace na kabelech vypadávala; po snížení na **`100 kHz`** běží stabilně na `SDA=21, SCL=22`.
3. **Opačná polarita osy Z:** Při otáčení doprava raw hodnota osy Z rostla, takže `GYRO_DIRECTION = -1.0f` způsoboval kladnou zpětnou vazbu (robot při jízdě rovně zatáčel a kroužil). Po změně na **`GYRO_DIRECTION = 1.0f`** se kalibrační test (`+90° R → -180° L → +90° R`) ustálil s přesností **±0,3°**!

Chování při startu (LED signalizace, modrá LED na desce nefunguje, proto se nepoužívá):
- **Bliká žlutá (`3 s`)**: odpočet před kalibrací — polož a pusť robota.
- **Svítí červená**: měří se `100` vzorků driftu v klidu (`rawOffset`, trvá ~1 s). Pokud červená zůstane svítit trvale, senzor neodpověděl.
- **3× blikne zelená**: kalibrace hotová, spouští se FreeRTOS úloha **`gyroTask` na Core 1** (`1000 Hz` integrace `angle += rate * dt`, filtr špiček `>1700 °/s`, mrtvé pásmo `0,15 °/s`).
- **Svítí žlutá**: RBCX je připravené.

### B. Řízení motorů — [rbcx/src/robot_pohyb.h](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/rbcx/src/robot_pohyb.h)
- **Konfigurace podvozku:** levý motor `M4` (`POLARITY_SWITCH_LEFT = false`), pravý motor `M1` (`POLARITY_SWITCH_RIGHT = true`), rozteč kol `225,0 mm`, průměry kol `68,0 / 68,3 mm`, převod enkodéru `1983,3` tiků na otáčku (převzato z `RBCX-VYSKOV-25`).
- **`turn_gyro()` + `align_gyro()`:** rozjezdová i brzdná rampa, anti-stall přidání výkonu při uvíznutí a jemné dotočení do tolerance `<0,8°`.
- **`move_straight_gyro()`:** S-křivkový rozjezd i brzdění podle enkodérů + plynulá PD korekce přímého směru podle gyroskopu (kompenzuje rozdíl průměrů kol).
- **Okamžité přerušení:** každá smyčka sleduje `motionAbortFlag()`, takže jakmile `taskUart` na Core 0 dostane `CMD_STOP`, pohyb se přeruší během milisekundy.

---

## 6. Jak funguje krokový simulátor (`mission_sim.h` + `sim_viz.py`)

Simulátor je navržený tak, aby se veškerá logika mise vyvíjela a testovala **bez rizika nárazu**, ale přitom běží v reálném C++ kódu přímo na ESP32 ([src/mission_sim.h](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/src/mission_sim.h)). Notebook ([sim_viz.py](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/sim_viz.py)) slouží jen jako „displej a tlačítka“.

### Dva zdroje výpočtu (`ZDROJ: ESP32` / `ZDROJ: PC`)
- **`ZDROJ: ESP32`:** PC posílá po USB příkazy typu `SIM STEP`, `SIM PLACE 1200 150`, `SIM SNAP`, `SIM ADD ...`. Všechno počítá ESP32 a zpět posílá kompaktní JSON stav hřiště.
- **`ZDROJ: PC` (`python3 sim_viz.py --local`):** Vestavěná třída `LocalMissionSim` v Pythonu zrcadlí stejnou logiku jako `mission_sim.h`. Spustí se automaticky, i když ESP32 není zapojené do USB.

### Dva režimy mapy (`MANUÁL` / `LIDAR`)
- **`MANUÁL`:** Levým klikem přidáváš svíčky (klávesy `1/2/3`: `volná`, `1 stěna`, `L-roh`), prostředním klikem nebo `W` měníš typ, kolečkem myši otáčíš stěnu a šipku po `±15°`, pravým klikem svíčku smažeš.
- **`LIDAR`:** Na hřišti se fialově vykreslují živé cíle z LiDARu. Tlačítko **`SNAPSHOT`** zafixuje aktuální svíčky, stěny i nájezdové šipky do mapy světa a pak si můžeš odkrokovat misi nad skutečným skenem.

### Posloupnost kroků pro každou svíčku
```mermaid
flowchart LR
    R["READY<br/>vyber nejbližší cíl"] --> V{"Stěna / svíčka<br/>v cestě?"}
    V -- "Ano" --> TV["TURN_TO_VIA -> DRIVE_TO_VIA<br/>objížďka kolem překážky"]
    TV --> TW["TURN_TO_WP -> DRIVE_TO_WP<br/>dojezd na začátek šipky (38 cm)"]
    V -- "Ne" --> TW
    TW --> TC["TURN_TO_CANDLE<br/>natočení po šipce na svíčku"]
    TC --> AC["APPROACH_CANDLE<br/>dojezd do kruhu (20 cm)"]
    AC --> EX["EXTINGUISH<br/>hašení (EX) + označení hotové"]
    EX --> BO["BACK_OFF<br/>couvnutí o 20 cm ven"]
    BO --> R
```

Ke každému kroku simulátor vypisuje i náhled příkazu, který by poslal podvozku. Při plánování kontroluje kolize každé úsečky proti svíčkám (rezerva `165 mm`) i proti stěnám (rezerva `145 mm`) a v případě potřeby vygeneruje objízdný bod **`VIA`**.

---

## 7. Přehled souborů v repozitáři

| Umístění | Úloha |
| :--- | :--- |
| [src/main.cpp](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/src/main.cpp) | Hlavní smyčka LiDAR ESP32, `spustTest()`, obsluha USB a UART1 |
| [src/robot_uart_protocol.h](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/src/robot_uart_protocol.h) | Sdílené 2 struktury (`PrikazPacket`, `StavPacket`) + checksum + send/read |
| [src/d200_types.h](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/src/d200_types.h) | Datové typy (`LidarPoint`, `WallSegment`, `Candle`, `TargetDetail`, `FilterConfig`) |
| [src/d200_driver.h](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/src/d200_driver.h) | Čtení paketů D200 ze `Serial2`, CRC8 a převod na `(x, y)` |
| [src/filter_pipeline.h](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/src/filter_pipeline.h) | Filtrování bodů (rozsah, intenzita, slepá zóna, FoV) |
| [src/detector.h](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/src/detector.h) | Detekce svíček, 30cm stěn, `StaticMapTracker` a `TargetDetail` |
| [src/comm_protocol.h](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/src/comm_protocol.h) | JSON protokol pro původní `lidar_viz.py` |
| [src/mission_sim.h](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/src/mission_sim.h) | Krokový simulátor mise se stěnami a `VIA` objížděním |
| [sim_viz.py](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/sim_viz.py) | Pygame okno simulátoru (ESP32 i `--local` režim bez hardwaru) |
| [rbcx/src/main.cpp](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/rbcx/src/main.cpp) | RBCX driver: `taskUart` (Core 0), `provedPrikaz()` a testovací tlačítka |
| [rbcx/src/robot_uart_protocol.h](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/rbcx/src/robot_uart_protocol.h) | Bajtově shodná kopie `src/robot_uart_protocol.h` |
| [rbcx/src/gyro_mpu6050.h](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/rbcx/src/gyro_mpu6050.h) | Přímý I2C driver MPU-6050/6500 (`100 kHz`), kalibrace s LED, 1000 Hz `gyroTask` |
| [rbcx/src/robot_pohyb.h](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/rbcx/src/robot_pohyb.h) | Řízení motorů RBCX (`M4`/`M1`) pomocí gyroskopu a enkodérů |

---

## 8. Jak to dál dotáhnout do plné soutěže (praktický postup)

1. **Ověřit `1000 mm` na zemi:** Stisknout `LEFT` na RBCX (nebo spustit `TEST` přes USB na hlavním ESP32) a změřit skutečnou dráhu. Pokud se liší od metru, upravit `PREVOD_MOTORU` nebo průměry kol v [rbcx/src/robot_pohyb.h](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/rbcx/src/robot_pohyb.h).
2. **Propojit simulátor s reálným pohybem:** Do `mission_sim.h` (nebo `src/main.cpp`) přidat přepínač `REAL`, kdy tlačítko `SIM STEP` místo posunu virtuálního robota zavolá přímo `jedAPockej()` / `otocAPockej()` / `posliDoRbcx(CMD_HASIT)`.
3. **Doplnit větrák do `CMD_HASIT`:** V [rbcx/src/main.cpp](file:///home/nik/Plocha/Programing/C++/Platformio/LIDAR_SVICKY_27/rbcx/src/main.cpp) zapnout výstup větráku (volný motor `M2`/`M3` nebo GPIO relé/MOSFET) po dobu kývání `±8°`.
4. **Spoléhat se při finálním dojezdu na LiDAR:** Po příjezdu na začátek šipky (`38 cm`) použít čerstvý sken z LiDARu k ověření, že svíčka leží přesně před větrákem, a podle něj upravit poslední malé dotočení a dojezd na `20 cm`.
5. **Spustit misi autonomně:** Jakmile bude krokování na hřišti spolehlivé, nahradit čekání na `SIM STEP` automatickým přechodem na další krok hned po `rbcxHotovo(id)` — a celou soutěžní jízdu odstartovat stiskem tlačítka přímo na RBCX (`stav.btnUp`).

---

## 9. Rychlý tahák k obhajobě projektu

- **Proč binární struktury místo textu?** Kratší kód (117 řádků místo ~450), menší zátěž CPU (žádné `snprintf`/`atof`/`strchr`), rychlejší přenos (`<0,5 ms` při `460 800 Bd`) a spolehlivá kontrola integrity přes `start` + XOR `checksum` + `end`.
- **Proč dvě desky ESP32?** Oddělení real-time řízení podvozku (motory, enkodéry, 1000 Hz gyroskop na RBCX) od výpočetně náročného zpracování 360° LiDARu a komunikace s PC; zároveň nedochází ke konfliktu na interním `Serial2` desky RBCX.
- **Jak řešíte chyby čtení I2C gyroskopu?** Vlastním přímým `Wire` ovladačem na `100 kHz` (podporuje i `WHO_AM_I = 0x70`), úvodní kalibrací `100` vzorků driftu v klidu se světelnou signalizací, odhozením špiček `>1700 °/s` a mrtvým pásmem `0,15 °/s`.
- **Jak se robot vyhne tomu, aby se k jedné svíčce vracel?** Při průjezdu `EXTINGUISH` si označí její pozici v mapě jako `extinguished = true` a v kroku `READY` vybírá pouze mezi zbývajícími nezhasnutými svíčkami (při zohlednění kolizí s ostatními svíčkami i 30cm stěnami přes `VIA` body).
