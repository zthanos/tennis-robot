# Τι διαφέρει από το αναμενόμενο

Η P2-100 **δεν** είναι μεταφορά της παλιάς Rev C σε PCB. Το σχηματικό ξεκινά
από το πραγματικό `as-built/perfboard-drive-test-v5.json`: διατηρεί ακριβώς τα
21 ενεργά pins του σημερινού J1 και προσθέτει μόνο τα τεκμηριωμένα νέα
interfaces. Τα παλιά intake encoders A8…A11 δεν επαναχρησιμοποιούνται, το BTS
#4 είναι DNP reserve και τα tilt limits/current-sense/FIT0186 encoder μένουν
NC/DNP επειδή δεν έχει αποφασιστεί pinout. Δεν υπάρχει layout και δεν
επιτρέπεται παραγγελία πριν περάσουν bench και πρώτο drive test.

# P2-100 — Φάση 2: μόνο σχηματικό KiCad 9

## 1. Αποτέλεσμα και όρια

Δημιουργήθηκε schematic-only project στο `hardware/pcb/p2-100/` για την
εγκεκριμένη αρχιτεκτονική B: χωριστή PCB στο `p297_perf_carrier` 75×115 mm και
keyed/latching IDC προς το Mega. Δεν υπάρχει `.kicad_pcb`, placement, routing,
Gerber, fabrication upload ή παραγγελία.

Παραδοτέα:

- `p2-100.kicad_pro`, `p2-100.kicad_sch`, το project-local symbol library και
  `sym-lib-table`·
- `p2-100-schematic.pdf` — μία σελίδα A2·
- `p2-100.net` — KiCad s-expression netlist·
- `p2-100-erc.rpt` — **0 errors, 0 warnings**. Δεν υπάρχουν warnings προς
  εξαίρεση ή αιτιολόγηση.

Το J1 της νέας PCB είναι keyed/latching IDC 2×25. Τα pins 1…21 κρατούν την
as-built αντιστοίχιση. Τα νέα signals αρχίζουν από το 22. Τα 36…50 είναι
NC/key/reserve, ώστε να μη μετατραπεί κανένα παλιό signal σιωπηρά.

## 2. Απαντήσεις Φάσης 1 που εφαρμόστηκαν

| Θέμα | Απόφαση στο σχηματικό |
|---|---|
| Αρχιτεκτονική | B, ξεχωριστή PCB στο 75×115 carrier· latching/keyed IDC προς Mega |
| Logic 5 V | Κανονικά από `MEGA_5V` (Mega από USB/Pi). `EXT_5V_IN` υπάρχει μόνο ως επιλογή μέσω JP1 `SOURCE_SELECT`: 1–2 Mega ή 2–3 external, ποτέ και τα δύο |
| D5065 controller | Δεν επιλέγεται. Το `FLYWHEEL_EXP` δίνει UART TX/RX, 2 PWM-capable pins, 2 GPIO, προαιρετικό fused 5 V και GND |
| FIT0186 encoder | Καμία ανάθεση. A8…A11 μένουν ελεύθερα/NC |
| Tilt endpoints / BTS current sense | Reserved DNP/NC connector J40, χωρίς Mega pin υπόθεση |
| BTS #4 | J24 και τα σχετικά pull-down footprints είναι DNP reserve |
| IR | Νέα D36/D37 διεπαφή, με 220 Ω series, DNP 1 nF και connector-side ESD |
| I²C pull-ups | Δεν τοποθετούνται. Υπάρχουν μόνο DNP footprints |
| E-stop | Το D33 είναι μόνο status. Η φυσική διακοπή motor power παραμένει εκτός PCB |

## 3. AS5600 — τι τεκμηριώθηκε και τι πρέπει να μετρηθεί

Το κοινό λευκό module που ταιριάζει στη φωτογραφική/label περιγραφή έχει
δημοσιευμένο reverse-engineered schematic με `R1=0R`, `R2/R3=10k` και
`R4=1k`. Σ' αυτό, το R1 γεφυρώνει `VDD5V`–`VDD3V3`, τα R2/R3 είναι pull-ups
των SDA/SCL προς VDD και το R4 φορτίζει το GPO/OUT προς GND. Η αντιστοίχιση
είναι ισχυρή αλλά **όχι ελεγχόμενη τεκμηρίωση της συγκεκριμένης παρτίδας**:
[δημοσιευμένο module schematic](https://talk.vanhack.ca/t/eddie-the-animatronic-dragon/14947/30).

Το datasheet του AS5600 ορίζει ότι σε 5 V το `VDD5V` παίρνει 4,5…5,5 V και το
`VDD3V3` είναι έξοδος του εσωτερικού LDO με capacitor προς GND. Μόνο στη
λειτουργία 3,3 V δένονται `VDD5V` και `VDD3V3`:
[AS5600 datasheet](https://s3.amazonaws.com/snapeda/datasheet/AS5600-SO_EK_AB_ams.pdf).

Άρα η προδιαγραφή harness είναι: **αφαίρεση R1, VCC=5 V και DIR→GND**. Πριν
τροφοδοτηθεί το πραγματικό module, ο χρήστης πρέπει να μετρήσει:

1. ότι R1 είναι πράγματι 0 Ω και γεφυρώνει VDD5V–VDD3V3·
2. ότι R2/R3 είναι 10 kΩ προς το rail που αναμένεται·
3. την πραγματική τιμή και σύνδεση R4·
4. ότι μετά την αφαίρεση R1 δεν υπάρχει συνέχεια VCC↔VDD3V3.

Το R4 δεν χρειάζεται αφαίρεση για I²C-only χρήση, αλλά το OUT/GPO μένει NC και
η σύνδεσή του πρέπει να επιβεβαιωθεί. Το connector J12 κρατά τη φυσική σειρά
του module `GND,OUT,VCC,DIR,SCL,SDA,GPO` και προσθέτει τρία NC key positions.

Το GY-521 J11 κρατά τη φυσική σειρά
`VCC,GND,SCL,SDA,XDA,XCL,AD0,INT` και ένα NC key. Χρησιμοποιούνται μόνο τα
τέσσερα πρώτα. Τα onboard 2,2 kΩ του GY-521 παράλληλα με τα 10 kΩ του AS5600
δίνουν περίπου 1,80 kΩ. Γι' αυτό τα R120/R121 της PCB είναι DNP.

## 4. Τροφοδοσία 5 V και load budget

Οι αριθμοί είναι **engineering budgets**, όχι μετρήσεις των συγκεκριμένων
modules. Είναι gate για bench μέτρηση πριν επιλεγούν τελικά PTCs ή external
supply.

| Κλάδος | Συσκευές | Budget συνεχούς ρεύματος | Schematic protection |
|---|---|---:|---|
| Encoders | 4 wheel encoders | έως 120 mA (30 mA/encoder budget) | F1 0,25 A hold preliminary |
| BTS logic | BTS #1, #2, #3 | 30…60 mA estimate | F2 0,15 A hold preliminary |
| I²C sensors | GY-521 + AS5600 | περίπου 15…20 mA budget | F3 0,20 A hold preliminary |
| IR | 2 emitter/receiver pairs | 60…100 mA estimate, module-dependent | μέσω F3 |
| LEDs/user | power + ARMED LED | έως 10 mA | series resistors |
| FLYWHEEL_EXP 5 V | controller-dependent | 0 mA fitted· 100 mA reserve | F4 0,10 A **DNP** |
| **Ενεργό σύνολο** | χωρίς FLYWHEEL_EXP | **περίπου 235…310 mA** | bench verify steady + inrush |

Design budget: 400 mA για margin, αλλά το τελικό επιτρεπτό ρεύμα από Mega/USB
δεν εγκρίνεται από τον πίνακα· μετριέται στο πλήρες harness. Το JP1 είναι
μοναδικό mutually-exclusive source selector. Το `MEGA_5V` και το
`EXT_5V_IN` δεν ενώνονται ποτέ παράλληλα.

## 5. Connector strategy και συνολικό κόστος harness

### 5.1 Επιλογή οικογένειας

Για τα external harnesses επιλέγεται JST PA 2,0 mm, vertical through-hole
header με latch. Contacts:

- `SPHD-001T-P0.5`, AWG 26…22 / 0,13…0,33 mm²·
- εναλλακτικά `SPHD-002T-P0.5`, AWG 28…24 / 0,08…0,21 mm².

Housings: `PAP-03V-S` … `PAP-15V-S`, ένα διαφορετικό circuit count ανά ενεργό
προορισμό. Η schematic επιλογή για PCB header είναι top-entry through-hole
**με boss**, αντίστοιχα `B03B-PASK-1` … `B15B-PASK-1`. Αν το μελλοντικό
layout αποδείξει ότι απαιτείται side-entry, αυτό θα είναι σημειωμένη αλλαγή
MPN και footprint — όχι σιωπηρή αντικατάσταση. Το επίσημο family sheet δίνει
terminals, sizes και τις δύο εκδόσεις header:
[JST PA family](https://www.jst.fr/core/file.get?path=doc%2Fjst%2Ffamily%2Fpdf%2FePA-F.pdf).

Το active connector matrix είναι:

| Ref | Προορισμός | Circuits | Κατειλημμένες επαφές |
|---|---|---:|---:|
| J31 | EXT 5 V input | 3 | 2 |
| J5/J6/J7/J8 | LF/LR/RF/RR encoders | 4/5/6/7 | 4 έκαστο |
| J2 | user panel | 8 | 6 |
| J11 | GY-521 | 9 | 4 |
| J12 | AS5600 | 10 | 5 |
| J13 | IR | 11 | 10 |
| J21/J22/J23 | BTS #1/#2/#3 | 12/13/14 | 6 έκαστο |
| J30 | FLYWHEEL_EXP | 15 | 8 |
| **Σύνολο** | 13 active housings | — | **69 contact ends** |

Το J24 BTS #4 (16 circuits) και J40 reserved tilt (10 circuits) είναι DNP και
δεν μπαίνουν στην αγορά πρώτης κατασκευής. Επειδή κάθε housing έχει μοναδικό
μέγεθος, το «+30% housings» στρογγυλοποιείται αναγκαστικά σε ένα επιπλέον
housing ανά part number: **2 τεμάχια από καθένα των PAP-03…PAP-15**. Για
contacts, 69×1,30=89,7 → **90 contact ends**. Για PCB headers απαιτείται ένα
από κάθε `B03B-PASK-1`…`B15B-PASK-1`· ένα δεύτερο ανά MPN είναι προαιρετικό
assembly spare.

### 5.2 Σύγκριση pre-crimp έναντι crimper

Τιμές planning snapshot 2026-11-29, με ΦΠΑ όπου αναφέρεται, χωρίς μεταφορικά.
Τα housings/headers (περίπου €12…25 για το παραπάνω μικτό lot και spares) είναι
κοινό κόστος και στις δύο επιλογές.

| Επιλογή | Ποσότητα και κόστος | Συνολικό planning cost |
|---|---|---:|
| (α) Γνήσια pre-crimp PA | `APAPA22K203`, 22 AWG, socket–socket 203 mm. Κοπή 45 leads δίνει 90 τερματισμένα pigtails· πρακτική αγορά 50 τεμ. × €0,2672 ≈ €13,36. Χρειάζεται insulated splice/extension και strain relief μετά τη μέτρηση μήκους | **περίπου €25…40** μαζί με housings/headers |
| (β) Raw contacts + crimper | Η ελάχιστη πρακτική strip αγορά είναι 100× `SPHD-001T-P0.5` × €0,0364 ≈ €3,64, συν bulk wire και `IWISS IWS-3220M` €38,15 | **περίπου €54…70** μαζί με housings/headers και wire |

Πηγή pre-crimp και quantity pricing:
[`APAPA22K203`](https://www.digikey.gr/en/products/detail/jst-sales-america-inc/APAPA22K203/9917383).

Πηγή contact strip/MOQ:
[`SPHD-001T-P0.5`](https://www.digikey.gr/en/products/detail/jst-sales-america-inc/SPHD-001T-P0-5/608766).

Ο συγκεκριμένος οικονομικός ratcheting crimper, αν επιλεγεί για μελλοντική
επανάχρηση, είναι ο **IWISS IWS-3220M**, AWG 32…20 / 0,03…0,52 mm². Die nests:
1,0 mm για 0,03…0,08 mm², 1,3 mm για 0,08…0,21 mm², 1,6 mm για
0,21…0,33 mm² και 1,9 mm για 0,21…0,52 mm²:
[`IWS-3220M`](https://www.hotend.eu/p/iwiss-iws-3220m-ratcheting-crimping-pliers).
Δεν είναι JST-qualified applicator· κάθε συνδυασμός wire/contact θέλει
crimp-height inspection και pull test.

**Σύσταση για μία P2-100:** (α), genuine pre-crimp PA. Είναι περίπου €25…30
φθηνότερο στο πρώτο robot και αφαιρεί το μεγαλύτερο tooling/quality risk. Η
αποδοχή αγοράς crimper δεν αλλάζει το αποτέλεσμα της αριθμητικής. Το (β)
γίνεται οικονομικό μόνο αν το εργαλείο μοιραστεί σε επόμενα harnesses. Δεν
γίνεται καμία αγορά μέχρι έγκριση και μέτρηση των τελικών cable lengths.

Για το Mega link χρησιμοποιείται ξεχωριστά 2×25, 2,54 mm shrouded keyed IDC
με latching ejectors και ribbon strain relief. Δεν απαιτεί individual-contact
crimper.

## 6. As-built ↔ schematic: υποχρεωτική 1:1 διασταύρωση

| As-built J1 | Mega pin / παλιό net | Net στο schematic | Προορισμός | Αλλαγή |
|---:|---|---|---|---|
| 1 | D32 | `START_ARM_D32` | J2 START | καμία |
| 2 | D33 | `ESTOP_STATUS_D33` | J2 E-stop status | καμία |
| 3 | D2 | `ENC_LF_A_D2_MCU` → R101 → `ENC_LF_A_D2` | J5 LF A | ίδιο pin, νέα 68 Ω protection |
| 4 | D22 | `ENC_LF_B_D22_MCU` → R102 → `ENC_LF_B_D22` | J5 LF B | ίδιο pin, νέα 68 Ω protection |
| 5 | D3 | `ENC_LR_A_D3_MCU` → R103 → `ENC_LR_A_D3` | J6 LR A | ίδιο pin, νέα 68 Ω protection |
| 6 | D23 | `ENC_LR_B_D23_MCU` → R104 → `ENC_LR_B_D23` | J6 LR B | ίδιο pin, νέα 68 Ω protection |
| 7 | D19 | `ENC_RR_A_D19_MCU` → R107 → `ENC_RR_A_D19` | J8 RR A | ίδιο pin, νέα 68 Ω protection |
| 8 | D25 | `ENC_RR_B_D25_MCU` → R108 → `ENC_RR_B_D25` | J8 RR B | ίδιο pin, νέα 68 Ω protection |
| 9 | D18 | `ENC_RF_A_D18_MCU` → R105 → `ENC_RF_A_D18` | J7 RF A | ίδιο pin, νέα 68 Ω protection |
| 10 | D24 | `ENC_RF_B_D24_MCU` → R106 → `ENC_RF_B_D24` | J7 RF B | ίδιο pin, νέα 68 Ω protection |
| 11 | D5 | `DRIVE_L_RPWM_D5` | J21 BTS #1 RPWM | καμία |
| 12 | D6 | `DRIVE_L_LPWM_D6` | J21 BTS #1 LPWM | καμία |
| 13 | D30 | `DRIVE_L_EN_D30` | χωριστά R_EN/L_EN προς J21 | ίδιο Mega pin, δύο driver-side 10 kΩ |
| 14 | D9 | `DRIVE_R_RPWM_D9` | J22 BTS #2 RPWM | καμία |
| 15 | D10 | `DRIVE_R_LPWM_D10` | J22 BTS #2 LPWM | καμία |
| 16 | D20/SDA | `I2C_SDA_D20_MCU` → R111 → `I2C_SDA` | J11 + J12 | ίδιο pin, νέα 0 Ω series option |
| 17 | D21/SCL | `I2C_SCL_D21_MCU` → R112 → `I2C_SCL` | J11 + J12 | ίδιο pin, νέα 0 Ω series option |
| 18 | 5 V | `MEGA_5V` | JP1 source select | ίδια πηγή, όχι πλέον άμεσο rail |
| 19 | D34 | `ARMED_LED_D34_RAW` → R1 → `ARMED_LED_D34` | R1 470 Ω → J2 LED | ίδιο as-built path |
| 20 | GND | `GND` | όλα τα logic/sensor returns | καμία |
| 21 | D31 | `DRIVE_R_EN_D31` | χωριστά R_EN/L_EN προς J22 | ίδιο Mega pin, δύο driver-side 10 kΩ |

Κανένα as-built signal δεν χάνεται και κανένα δεν αλλάζει Mega pin. Οι παλιοί
split J9/J13 και J10/J14 συνενώνονται σε ένα keyed connector ανά BTS, αλλά τα
ίδια έξι logic/power signals διατηρούνται.

### 6.1 Νέα ή reserved IDC pins

| J1 pin | Net | Κατάσταση |
|---:|---|---|
| 22/23/24 | `TILT_RPWM_D44`, `TILT_LPWM_D45`, `TILT_EN_D40` | ΝΕΟ BTS #3 |
| 25/26 | `IR_ENTRY_D36_MCU`, `IR_EXIT_D37_MCU` → series protection → `IR_ENTRY_D36`, `IR_EXIT_D37` | ΝΕΟ IR |
| 27/28 | `FLYWHEEL_UART_TX_D14`, `FLYWHEEL_UART_RX_D15` | ΝΕΟ generic expansion |
| 29/30 | `FLYWHEEL_PWM1_D7`, `FLYWHEEL_PWM2_D8` | ΝΕΟ generic expansion |
| 31/32 | `FLYWHEEL_GPIO1_D26`, `FLYWHEEL_GPIO2_D27` | ΝΕΟ generic expansion |
| 33/34/35 | D46/D11/D42 | BTS #4 reserved, DNP |
| 36…50 | NC/key/reserve | καμία ηλεκτρική σύνδεση |

### 6.2 As-built passives

| As-built | Σχηματικό P2-100 | Σημείωση |
|---|---|---|
| R1 470 Ω | R1 470 Ω, D34 raw → ARMED LED | ίδιο path/value |
| R2 10 kΩ κοινό BTS #1 EN | R2/R3, 10 kΩ σε R_EN/L_EN | ίδια λειτουργία fail-safe, αλλά πλέον δύο ανεξάρτητα driver-side resistors |
| R3 10 kΩ κοινό BTS #2 EN | R4/R5, 10 kΩ σε R_EN/L_EN | ίδια λειτουργία fail-safe, με σημειωμένη αλλαγή references/topology |
| C2 220 µF/25 V | C2 220 µF/25 V | διατηρείται στο selected logic rail |
| C3…C6 100 nF | C3…C6 100 nF | διατηρούνται, ένα budgeted ανά wheel encoder |
| C7/C8 100 nF | C7/C8 100 nF | διατηρούνται για drive BTS logic |
| C9 100 nF | C9 100 nF | διατηρείται για IMU |
| — | C10/C11/C12 100 nF | **ΝΕΑ**: BTS #3, AS5600, IR |

## 7. Προστασίες και testability του schematic

- 68 Ω σε κάθε wheel-encoder A/B και DNP 1 nF μετά τη σειρά·
- 220 Ω + DNP 1 nF στα D36/D37·
- low-capacitance 5 V ESD-array placeholder ανά external connector group,
  με τελικό MPN μετά cable/ESD review·
- 0 Ω I²C series options και DNP SDA/SCL pull-ups·
- 2×10 kΩ ανά ενεργό BTS, ένα για R_EN και ένα για L_EN, σημειωμένα
  `Assembly: driver-side`·
- δύο ξεχωριστές tilt EN διαδρομές. Τα 0 Ω links προς D40 είναι DNP μέχρι να
  οριστούν/δοκιμαστούν τα direction-specific limit cuts·
- C2 220 µF bulk· τα as-built C3…C9 100 nF διατηρούνται για τους τέσσερις
  encoders, τους δύο drive BTS και το IMU· C10…C12 είναι ΝΕΑ για BTS #3,
  AS5600 και IR· protected-rail power LED·
- test point για κάθε ενεργό signal, για τα rails πριν/μετά protection και
  για GND.

Μόνο logic 5 V/GND και signals περνούν από την P2-100. 12 V, B+/B−, M+/M−,
motor current και το φυσικό E-stop power path απαγορεύονται.

## 8. Επαλήθευση και stop condition

Εκτελέστηκαν με `kicad-cli 9.0.8`:

```text
kicad-cli sch erc --exit-code-violations -o p2-100-erc.rpt p2-100.kicad_sch
kicad-cli sch export pdf -o p2-100-schematic.pdf p2-100.kicad_sch
kicad-cli sch export netlist --format kicadsexpr -o p2-100.net p2-100.kicad_sch
```

Αποτέλεσμα ERC: **0 errors, 0 warnings**. Το PDF ελέγχθηκε οπτικά ως
μονόφυλλο A2 χωρίς clipping. Η netlist περιέχει όλα τα as-built nets του
πίνακα §6 και τα νέα nets του §6.1.

Η Φάση 2 σταματά εδώ. Δεν υπάρχει layout και δεν επιλέγεται/αγοράζεται
connector tooling, PCB ή BLDC controller. Επόμενο gate: continuity/polarity
bench test, μετρήσεις AS5600/load/harness, ERC επανέλεγχος μετά τις αποφάσεις
στα DNP και επιτυχές πρώτο drive test. **Παραγγελία PCB μόνο μετά από αυτά.**
