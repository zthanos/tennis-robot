# P2-100 — PCB motion + tilt + sensors — Φάση 1: απαιτήσεις και αρχιτεκτονική

## Τι διαφέρει από το αναμενόμενο

Η κολλημένη πλακέτα **δεν είναι** η Rev C του
`unified-keyed-perfboard-wiring-el.md`. Η πηγή αλήθειας είναι το
`as-built/perfboard-drive-test-v5.json` (perfboard 30×42): περιγράφει drive-only
πλακέτα με δύο BTS7960, τέσσερις wheel encoders, START/E-stop/LED και IMU.
Δεν έχει τα δύο παλιά intake BTS, τα δύο intake encoders ή τα IR της Rev C.
Το J1 είναι 2×18, αλλά μόνο οι επαφές 1…21 χρησιμοποιούνται· οι 22…36 είναι
NC. Επίσης υπάρχουν μόνο δύο 10 kΩ EN pull-down συνολικά, ένα ανά κοινό EN
net των δύο drive BTS, όχι δύο ανεξάρτητα pull-down ανά BTS.

Η νέα PCB επομένως δεν πρέπει να αντιγράψει τη Rev C. Ξεκινά από το παρακάτω
as-built netlist και προσθέτει μόνο τις τεκμηριωμένες απαιτήσεις της τρέχουσας
σχεδίασης. Κάθε τέτοια προσθήκη σημειώνεται **ΝΕΟ**. Σημεία χωρίς ορισμένο
pinout ή επιλεγμένο εξάρτημα παραμένουν ανοιχτά και δεν επιτρέπεται να
συμπληρωθούν με υπόθεση σε schematic/PCB.

**Απόφαση Φάσης 1:** προτιμάται η αρχιτεκτονική **B, χωριστή PCB στον υπάρχοντα
`p297_perf_carrier` με latching/keyed IDC προς Mega**. Είναι η μόνη επιλογή με
ήδη τεκμηριωμένο μηχανικό envelope και pattern οπών. Η A μένει εναλλακτική
μόνο μετά από φυσικό dry-fit της ακρυλικής θήκης. Δεν δημιουργείται ακόμη
KiCad project και δεν γίνεται παραγγελία ή upload.

## 1. Πηγές και όρια της παρούσας φάσης

Χρησιμοποιήθηκαν, με αυτή τη σειρά προτεραιότητας:

1. `docs/hardware/as-built/perfboard-drive-test-v5.json` — τι είναι πράγματι
   κολλημένο σήμερα.
2. `arduino/motion/drive_test_mega/drive_test_mega.ino` και
   `docs/hardware/electronics-status-el.md` — επαληθευμένο drive-test pinout.
3. `docs/current-design-el.md` — κοινό tilting flywheel, BTS #3, AS5600 και
   σημερινές ανοιχτές αποφάσεις.
4. `docs/hardware/unified-keyed-perfboard-wiring-el.md` — παλιό σχέδιο Rev C,
   μόνο για σύγκριση και ιστορικό dual intake.

Το διαθέσιμο εργαλείο είναι `kicad-cli 9.0.8`, αλλά η Φάση 1 σταματά σε
απαιτήσεις, netlist και αρχιτεκτονική. Δεν περιλαμβάνει schematic, footprint,
placement, routing, Gerbers ή BOM αγοράς.

## 2. As-built netlist από το JSON

### 2.1 J1 — Mega, 2×18

Η αρίθμηση και οι ονομασίες που είναι αποθηκευμένες στο JSON είναι:

| J1 pin | Mega net | J1 pin | Mega net | J1 pin | Mega net |
|---:|---|---:|---|---:|---|
| 1 | D32 | 8 | D25 | 15 | D10 |
| 2 | D33 | 9 | D18 | 16 | D20/SDA |
| 3 | D2 | 10 | D24 | 17 | D21/SCL |
| 4 | D22 | 11 | D5 | 18 | 5V από Mega |
| 5 | D3 | 12 | D6 | 19 | D34 |
| 6 | D23 | 13 | D30 | 20 | GND από Mega |
| 7 | D19 | 14 | D9 | 21 | D31 |

Τα J1 pins 22…36 είναι NC. Δεν υπάρχει τεκμηριωμένο key pin στο as-built
J1· το `2×18` δεν πρέπει να μετατραπεί σιωπηρά στο `2×17 + KEY-NC` της Rev C.

### 2.2 As-built connectors

| Ref | Φυσική σειρά pin | As-built σύνδεση / λειτουργία |
|---|---|---|
| J2 | 1 D32, 2 GND, 3 D33, 4 GND, 5 LED_D34 μετά το R1, 6 GND | user panel: START, E-stop status, ARMED LED |
| J3 | 1…6 κοινό 5V | bus από J1/18, δηλωμένο «FROM MEGA ONLY» |
| J4 | 1…5 κοινό GND | bus από J1/20 |
| J5 | D2, D22, 5V, GND | encoder LF, σειρά **A,B,5V,GND** |
| J6 | D3, D23, 5V, GND | encoder LR, σειρά **A,B,5V,GND** |
| J7 | D18, D24, 5V, GND | encoder RF, σειρά **A,B,5V,GND** |
| J8 | D19, D25, 5V, GND | encoder RR, σειρά **A,B,5V,GND** |
| J9 | D5, D6, D30, D30 | BTS #1 drive-left: RPWM, LPWM, R_EN, L_EN με κοινό EN |
| J10 | D9, D10, D31, D31 | BTS #2 drive-right: RPWM, LPWM, R_EN, L_EN με κοινό EN |
| J11 | D20/SDA, D21/SCL | IMU I²C signals |
| J12 | 5V, GND | IMU power |
| J13 | 5V, GND | BTS #1 logic power |
| J14 | 5V, GND | BTS #2 logic power |

Οι J5…J8 είναι η δεσμευτική as-built σειρά `A,B,5V,GND`, όχι η σειρά
`5V,GND,A,B` της Rev C. Το GY-521 δεν έχει σήμερα ενιαίο J_IMU: τα signals
είναι στο J11 και η τροφοδοσία στο J12.

### 2.3 As-built passives και rails

| Ref | Τι συνδέει το JSON | Παρατήρηση |
|---|---|---|
| R1 | D34 → J2/5 | 470 Ω σε σειρά με ARMED LED |
| R2 | D30/common R_EN+L_EN → GND | 10 kΩ, ένας pull-down για όλο το BTS #1 EN net |
| R3 | D31/common R_EN+L_EN → GND | 10 kΩ, ένας pull-down για όλο το BTS #2 EN net |
| C2 | Mega 5V ↔ GND | 220 µF/25 V, bulk logic decoupling |
| C3, C4 | 5V ↔ GND κοντά στα J5, J6 | 100 nF ανά encoder |
| C5, C6 | 5V ↔ GND κοντά στα J7, J8 | 100 nF ανά encoder |
| C7, C8 | 5V ↔ GND κοντά στα J13, J14 | 100 nF ανά BTS logic feed |
| C9 | 5V ↔ GND κοντά στο J12 | 100 nF για IMU |

Δεν υπάρχει external regulated-5V input ή source-select jumper. Όλο το
as-built 5V rail προέρχεται από το Mega. Δεν υπάρχουν στο JSON IR pull-ups,
ESD/TVS, line series resistors, sensor polyfuse ή power LED.

## 3. Πλήρης σύγκριση as-built ↔ παλιό Rev C

| Θέμα | As-built JSON | Rev C | Διαφορά / συνέπεια για P2-100 |
|---|---|---|---|
| Κατάσταση | Πραγματικά κολλημένο drive-test board | «πλήρης λογική netlist, όχι ακόμη εγκεκριμένη για κόλληση» | Το as-built υπερισχύει |
| Board coordinates | `cols=30`, `rows=42` | C1…C42 και R1…R30 | Ίδιο nominal 120×80/2,54 mm format με αντεστραμμένα ονόματα αξόνων· δεν αντιγράφονται θέσεις χωρίς coordinate conversion |
| Mega connector | J1 2×18, pins 1…21 active, 22…36 NC | IDC 2×17, 33 signals/power + pin 34 KEY-NC | Άλλο μέγεθος, pin count, pin order και keying |
| Mega signal set | drive, 4 wheel encoders, user, I²C, 5V/GND | επιπλέον D44/D45/D40, D46/D11/D42, A8…A11, D36/D37 | Τα πρόσθετα Rev C nets δεν είναι κολλημένα |
| Mega pin order | αρχίζει D32,D33,D2,D22… | αρχίζει D5,D6,D30,D9… | Καμία pin-to-pin συμβατότητα harness |
| User connector | J2 unkeyed 2×3 pins | J_USER keyed IDC 2×3 | Ίδιο λογικό pinout, διαφορετικός connector/θέση |
| BTS count | 2 drive BTS | 4 BTS: 2 drive + 2 intake | J_IL/J_IR της Rev C απουσιάζουν |
| BTS connector split | J9/J10 CTRL 1×4 και J13/J14 logic 1×2 | τέσσερα ζεύγη PWR 1×2 + CTRL 1×4 | Η λογική διάσπαση είναι ίδια μόνο για τα δύο drive BTS |
| Drive BTS signals | D5/D6/D30 και D9/D10/D31 | ίδια | Διατηρούνται |
| EN topology | R_EN και L_EN βραχυκυκλωμένα ανά BTS πάνω στην perfboard | επίσης κοινό EN ανά BTS | Δεν επαρκεί για direction-specific tilt limit |
| EN pull-downs | 2×10 kΩ συνολικά πάνω στην perfboard, ένα ανά κοινό drive EN | 8×10 kΩ, δύο ανά BTS, κοντά στον driver/στο καλώδιο | Το as-built δεν παρέχει ανεξάρτητο fail-safe pull-down ανά R_EN/L_EN και δεν προστατεύει tilt/reserve |
| Encoder count | 4 wheel encoders | 6: 4 wheel + 2 intake | Τα intake encoder headers απουσιάζουν |
| Encoder order | A,B,5V,GND | 5V,GND,A,B | Η καλωδίωση είναι ασύμβατη παρά τα ίδια signals |
| Wheel encoder pins | LF D2/D22, LR D3/D23, RF D18/D24, RR D19/D25 | ίδια | Διατηρούνται |
| Intake encoder pins | κανένα | IL A10/A11, IR A8/A9 | Δεν είναι as-built· ως intake καταργούνται από το current design |
| IR | κανένας connector, κανένα D36/D37 | J_IR 2×5, D36/D37 και δύο 10 kΩ pull-ups | Ολόκληρη η IR διεπαφή της Rev C απουσιάζει |
| IMU connector | J11 SDA,SCL + J12 5V,GND | ενιαίο J_IMU: 5V,GND,SDA,SCL | Αλλαγή connector και pin order |
| 5V architecture | Mega 5V only, J3 bus | MEGA_5V ή EXT_REG_5V μέσω JP_PWR | Δεν υπάρχουν source select, external input ή διαχωρισμένο LOGIC_5V |
| GND | J4 common bus από Mega | κοινό Mega/external GND bus | As-built δεν έχει external source branch |
| Bulk capacitor | C2 220 µF/25 V στο Mega 5V | 220 µF/≥10 V στο LOGIC_5V κοντά στο PWR_IN | Ίδια ονομαστική χωρητικότητα, άλλη power architecture/θέση |
| 100 nF | C3…C9: 7 τεμάχια | 13 τεμάχια | Λείπουν τα 2 intake encoder, 2 intake BTS logic και 2 IR receiver decouplers |
| LED resistor | R1 470 Ω D34→LED | 470 Ω D34→LED | Διατηρείται |
| Power connectors | J3/J4 buses μόνο | JP_PWR 1×3 + PWR_IN 1×2 | Απουσιάζουν από as-built |
| Mechanical connector plan | απλά headers όπως δηλώνονται στο JSON | keyed faceplate/IDC και συγκεκριμένες C/R θέσεις | Η Rev C faceplate δεν περιγράφει την κολλημένη πλακέτα |

## 4. Netlist τρέχουσας σχεδίασης

Η στήλη «Κατάσταση» αναφέρεται στην P2-100 σε σχέση με το as-built. Το
«ΝΕΟ» σημαίνει ότι απαιτεί νέα διαδρομή/connector/προστασία στην PCB, όχι ότι
έχει ήδη υλοποιηθεί ή εγκριθεί pin assignment.

| Σήμα | Mega pin | Προορισμός | Κατάσταση |
|---|---|---|---|
| DRIVE_L_RPWM | D5 | BTS #1 RPWM | ΙΣΧΥΕΙ — as-built |
| DRIVE_L_LPWM | D6 | BTS #1 LPWM | ΙΣΧΥΕΙ — as-built |
| DRIVE_L_R_EN | D30 | BTS #1 R_EN | ΙΣΧΥΕΙ, αλλά αποκτά δικό του 10 kΩ pull-down |
| DRIVE_L_L_EN | D30 | BTS #1 L_EN | ΙΣΧΥΕΙ, αλλά αποκτά δικό του 10 kΩ pull-down |
| DRIVE_R_RPWM | D9 | BTS #2 RPWM | ΙΣΧΥΕΙ — as-built |
| DRIVE_R_LPWM | D10 | BTS #2 LPWM | ΙΣΧΥΕΙ — as-built |
| DRIVE_R_R_EN | D31 | BTS #2 R_EN | ΙΣΧΥΕΙ, αλλά αποκτά δικό του 10 kΩ pull-down |
| DRIVE_R_L_EN | D31 | BTS #2 L_EN | ΙΣΧΥΕΙ, αλλά αποκτά δικό του 10 kΩ pull-down |
| ENC_LF_A / B | D2 / D22 | wheel encoder LF, A/B | ΙΣΧΥΕΙ — as-built |
| ENC_LR_A / B | D3 / D23 | wheel encoder LR, A/B | ΙΣΧΥΕΙ — as-built |
| ENC_RF_A / B | D18 / D24 | wheel encoder RF, A/B | ΙΣΧΥΕΙ — as-built |
| ENC_RR_A / B | D19 / D25 | wheel encoder RR, A/B | ΙΣΧΥΕΙ — as-built |
| START_ARM | D32 | NO switch προς GND, INPUT_PULLUP | ΙΣΧΥΕΙ — as-built |
| ESTOP_STATUS | D33 | NC contact προς GND, open=fault/pressed/disconnected | ΙΣΧΥΕΙ μόνο ως ένδειξη· δεν είναι το power cut |
| ARMED_LED | D34 | 470 Ω → LED+· LED−→GND | ΙΣΧΥΕΙ — as-built, αλλά το σημερινό LED fault πρέπει να λυθεί πριν release |
| IMU_SDA / SCL | D20 / D21 | GY-521/MPU6050 0x68/0x69 | ΙΣΧΥΕΙ, σε νέο ενιαίο J_IMU |
| J_IMU power/order | 5V / GND | GY-521, σειρά **VCC,GND,SCL,SDA** | ΝΕΟ connector/order σε σχέση με τα split J11/J12 και διαφορετικό από Rev C |
| TILT_RPWM / LPWM | D44 / D45 | BTS #3 → FIT0186+Tr8×2 | **ΝΕΟ**, τεκμηριωμένα pins |
| TILT_R_EN / L_EN | D40 σήμερα, αλλά χωριστά hardware paths | BTS #3 enable προς τις δύο κατευθύνσεις | **ΝΕΟ**· δεν επιτρέπεται απλό κοινό EN πριν οριστεί direction-specific limit circuit |
| BTS3_LOGIC_5V/GND | 5V/GND | BTS #3 logic only | **ΝΕΟ**· motor 12 V μένει εκτός PCB |
| RESERVE_RPWM / LPWM | D46 / D11 | BTS #4 εφεδρικό | **ΝΕΟ / ΕΦΕΔΡΙΚΟ** σύμφωνα με current design· να μη θεωρηθεί actuator |
| RESERVE_R_EN / L_EN | D42 σήμερα | BTS #4 enable | **ΝΕΟ / ΕΦΕΔΡΙΚΟ**, δύο 10 kΩ pull-down |
| AS5600_SDA / SCL | D20 / D21 | AS5600 hinge angle, 0x36 | **ΝΕΟ**, κοινό I²C με IMU· breakout voltage/pull-ups ανοιχτά |
| IR_ENTRY / IR_EXIT | D36 / D37 | break-beam receivers, active-low/open-collector όπως στα υπάρχοντα docs | **ΝΕΟ** σε σχέση με as-built· ίσχυε μόνο στο παλιό Rev C plan |
| IR emitter/receiver power | sensor 5V/GND | δύο entry/exit break-beam ζεύγη | **ΝΕΟ**, μέσω fused sensor rail |
| Παλιό ENC_IL A/B | A10/A11 | παλιός intake-left encoder | **ΚΑΤΑΡΓΕΙΤΑΙ ως intake** |
| Παλιό ENC_IR A/B | A8/A9 | παλιός intake-right encoder | **ΚΑΤΑΡΓΕΙΤΑΙ ως intake** |
| FIT0186 encoder A/B | ανοιχτό: πιθανό A8/A9 ή A10/A11, όχι αποφασισμένο | προαιρετικό diagnostic screw/motor feedback | **ΝΕΟ / ΑΝΟΙΧΤΟ**· δεν είναι authoritative angle feedback |
| TILT_LIMIT_LOW/HIGH | Mega pins ανοιχτά | switches −3°/+20° και ανεξάρτητο homing/reference | **ΝΕΟ / ΑΝΟΙΧΤΟ**· απαιτούνται και hardware direction cuts |
| BTS3 R_IS/L_IS | ADC pins ανοιχτά | stall diagnostics μετά από calibration | **ΝΕΟ / ΑΝΟΙΧΤΟ**· thresholds και connector δεν έχουν οριστεί |
| D5065 control 1/2 | ανοιχτό | δύο ανεξάρτητοι BLDC controllers | **ΝΕΟ / ΜΠΛΟΚΑΡΙΣΜΕΝΟ** μέχρι επιλογή ESC/ODrive/controller |
| D5065 speed/current/fault | ανοιχτό | telemetry/closed-loop/safe-disable από τους controllers | **ΝΕΟ / ΜΠΛΟΚΑΡΙΣΜΕΝΟ**· δεν είναι γνωστό ποια signals φτάνουν στο Mega |

### 4.1 Ειδικές αποφάσεις και απαγορεύσεις

- Τα `A8…A11` απελευθερώνονται από την παλιά λειτουργία intake. Δεν
  ανατίθενται αυτόματα στον encoder FIT0186. Αν χρησιμοποιηθεί αυτός ο
  encoder, επιλέγεται ένα ζεύγος μετά από firmware/PCINT review και το άλλο
  μένει reserve ή NC.
- Το AS5600 στο hinge είναι το primary absolute tilt feedback. Ο encoder του
  FIT0186 είναι μόνο προαιρετικός diagnostic sensor για screw/motor motion,
  stall και backlash.
- Οι δύο D5065 **δεν οδηγούνται από BTS7960**. Η τεκμηρίωση απαιτεί δύο
  ανεξάρτητα current/speed loops, telemetry, current limit, safe disable και
  bus over-voltage handling, αλλά controller δεν έχει επιλεγεί. Συνεπώς δεν
  ορίζονται PWM/STEP-DIR/UART/CAN/fault pins στην παρούσα φάση.
- Το GY-521 συνδέεται σε ενιαίο J_IMU με τη ζητούμενη σειρά
  `VCC,GND,SCL,SDA`. Η πραγματική σήμανση του συγκεκριμένου module ελέγχεται
  πριν κατασκευαστεί harness.
- Το D33 είναι fail-safe status input προς firmware, **όχι** safety power
  path. Το E-stop πρέπει να κόβει φυσικά motor power με ανεξάρτητο
  relay/contactor/power chain.

## 5. Αμετάβλητοι ηλεκτρικοί κανόνες

1. Στην PCB περνούν μόνο signals και ρυθμισμένα logic/sensor 5V και GND.
   **Ποτέ** 12 V, Parkside/raw battery, B+/B−, M+/M− ή ρεύμα μοτέρ.
2. Κάθε BTS έχει δύο ανεξάρτητα 10 kΩ pull-down: `R_EN→GND` και
   `L_EN→GND`. Για πραγματικό fail-safe σε αποσύνδεση, βρίσκονται στην πλευρά
   του driver ή σε μόνιμο driver-side adapter/harness. Footprints μόνο στην
   κεντρική PCB δεν προστατεύουν τον BTS όταν αποσυνδεθεί όλο το καλώδιο.
3. Τα drive EN μπορούν να οδηγούνται από το ίδιο Mega pin ανά BTS, αλλά δεν
   πρέπει να συγχωνεύονται πριν από τους δύο pull-down. Στο tilt, R_EN και
   L_EN παραμένουν χωριστές hardware διαδρομές για direction-specific limits.
4. Το E-stop power cut, οι ασφάλειες motor rail και το tilt fused regulated
   12 V stage μένουν εκτός PCB. Η PCB επιτρέπεται μόνο να παρακολουθεί status.
5. Το 5V source δεν οριστικοποιείται πριν μετρηθεί συνολικό sensor/logic load.
   Δεν επιτρέπεται παράλληλη σύνδεση Mega 5V και external regulated 5V.

## 6. Αρχιτεκτονική A/B

Το P2-97 logic box έχει τρεις rear-removable carriers. Τα τεκμηριωμένα
μηχανικά δεδομένα είναι:

- Mega στην ακρυλική θήκη: 60×110 mm, envelope ύψους 22 mm στο παλιό CAD,
  carrier 66×116 mm, τέσσερις case holes/spacers.
- perfboard: 80×120 mm, οπές 75×115 mm, υπάρχων `p297_perf_carrier`
  86,4×126,4 mm με cross-slots.
- οι τρεις tray στάθμες απέχουν περίπου 26 mm.

| Κριτήριο | A — Mega shield | B — χωριστή PCB στο perf_carrier + latching IDC |
|---|---|---|
| Κίνδυνος αποσύνδεσης | Χαμηλότερος ηλεκτρικά: δεν υπάρχει ενδιάμεσο Mega cable. Απαιτούνται όμως σωστά stackable headers και βίδες/αποστάτες, αλλιώς οι κραδασμοί φορτίζουν τα headers | Χαμηλός αλλά όχι μηδενικός: δύο επιπλέον interfaces. Μειώνεται με keyed shrouded headers, strain relief και latching ejectors |
| Συναρμολόγηση | Απλή μόνο αν αφαιρεθεί εύκολα το Mega και υπάρχει πρόσβαση σε όλα τα shield screws/connectors | Ένα επιπλέον IDC cable, αλλά η PCB βγαίνει ανεξάρτητα από το Mega και επιτρέπει bench probing/service |
| Service | Βλάβη/αλλαγή shield απαιτεί λύσιμο του Mega stack· δυσκολότερη πρόσβαση στα κάτω pins | Καλύτερη: rear-removable carrier, ορατά connectors/test points, ανεξάρτητη αντικατάσταση PCB ή Mega |
| Χώρος P2-97 | Μπορεί να ελευθερώσει το μεσαίο perf tray, αλλά αυξάνει ύψος πάνω από το Mega | Χρησιμοποιεί ακριβώς την ήδη σχεδιασμένη μεσαία θέση και το 75×115 pattern |
| Ακρυλική θήκη 60×110 | Το footprint πιθανόν είναι συμβατό με Mega, αλλά **δεν είναι αποδεδειγμένο το ελεύθερο ύψος, η πρόσβαση στα headers ή οι οπές shield** | Δεν επηρεάζεται· το Mega μένει στην υπάρχουσα θήκη |
| Καλωδίωση προς εξωτερικά harnesses | Όλα τα external cables συγκεντρώνονται πάνω στο Mega stack και αυξάνουν moment/strain | Τα external cables τερματίζουν στη στερεωμένη PCB, όχι στα Mega headers |
| Κόστος | Λιγότερα IDC parts/cable, αλλά stackable Mega headers και πιθανή νέα/τροποποιημένη θήκη | Πρόσθετα δύο shrouded IDC headers + ribbon cable· κρατά υπάρχον carrier/case |
| Κύριος κίνδυνος | Μηχανικό fit και connector access που δεν έχουν μετρηθεί | Λάθος/χαλαρό IDC, αντιμετωπίσιμο με key + latch + strain relief |

### 6.1 Έλεγχος επιλογής A με την ακρυλική θήκη

Η repository τεκμηρίωση δίνει μόνο εξωτερικό envelope 60×110×22 mm και τις
τέσσερις οπές της θήκης. Δεν δίνει εσωτερικό ύψος από τα Mega headers μέχρι
την επάνω ακρυλική πλάκα, cut-outs για shield connectors ή βίδες που να
δένουν shield και Mega μαζί. Άρα η A **δεν εγκρίνεται μηχανικά** στην παρούσα
φάση. Για να ξαναμπεί σε επιλογή χρειάζονται:

1. φωτογραφία/μέτρηση της επάνω πλάκας και των header openings,
2. ύψος από Mega PCB έως εσωτερική επιφάνεια καπακιού,
3. dry-fit standard Mega proto shield με stackable headers,
4. επαλήθευση ότι το τελικό stack χωρά στο περίπου 26 mm tray pitch και ότι
   οι βίδες/αποστάτες δεν φορτίζουν τα headers.

Μέχρι τότε επιλέγεται B. Δεν απαιτεί αλλαγή του released P2-97 carrier και
διατηρεί το Mega στην ήδη μετρημένη ακρυλική θήκη.

## 7. Πρόταση βυσμάτων και anti-misplug στρατηγική

### 7.1 Προτεινόμενη οικογένεια

- **Mega ↔ PCB:** 2,54 mm ribbon IDC, shrouded box headers με polarization
  key και **latching ejectors** και στα δύο άκρα. Το cable έχει strain-relief
  clamp. Ένα blocked/missing key position είναι NC και δεν χρησιμοποιείται
  ως GND ή supply.
- **PCB ↔ BTS / encoders / user / IR / I²C sensors:** JST **PA 2,0 mm** ή
  ισοδύναμη γνήσια θετικά ασφαλιζόμενη wire-to-board οικογένεια. Είναι
  συμπαγέστερη για το P2-97 από Micro-Fit και έχει latch.
- **Πιο βαριά/συχνά service harnesses:** Molex **Micro-Fit 3.0** ως
  εναλλακτική, ειδικά αν χρησιμοποιηθούν έτοιμα pre-crimped leads. Δεν
  χρειάζεται για motor power στην PCB· η μεγαλύτερη οικογένεια επιλέγεται
  μόνο για μηχανική αντοχή, όχι για ρεύμα μοτέρ.

Δεν προτείνεται απλό Dupont ή unshrouded pin header για τελικό harness.

### 7.2 Κανένα λάθος βύσμα στην ίδια θέση

Η πολικότητα ενός housing δεν εμποδίζει τη μεταφορά του σε άλλο ίδιο
header. Χρειάζεται connector map με **μοναδικό circuit count ή μοναδικό
μηχανικό key ανά προορισμό**. Πρακτική baseline:

- IDC Mega: μοναδικό μέγεθος και blocked key pin.
- J_USER και J_IMU: διαφορετικό circuit count, παρότι και τα δύο έχουν λίγα
  πραγματικά nets· τα πρόσθετα positions είναι `NC_KEY`, όχι ηλεκτρικά nets.
- Wheel encoders LF/LR/RF/RR και προαιρετικός FIT encoder: διαφορετικά
  housing sizes ή κατασκευαστικά key-plugs ανά θέση. Η χρωματική ετικέτα
  χρησιμοποιείται μόνο ως δεύτερη άμυνα.
- BTS #1/#2/#3/#4: διαφορετικό circuit count/keying. Το BTS #3 χρειάζεται
  διαφορετική pinout class επειδή έχει χωριστά R_EN/L_EN και hardware limit
  paths. Δεν επιτρέπεται ίδιο 6-pin plug για όλους με μόνη διάκριση label.
- IR και AS5600: διαφορετικά από encoder/IMU connectors ακόμη και αν ο
  αριθμός πραγματικών αγωγών συμπίπτει.

Το τελικό connector matrix θα οριστεί αφού κλείσουν τα ανοιχτά signals, ώστε
να μη δημιουργηθούν άχρηστα housings ή κρυφά spare pins. Κάθε NC key position
μένει χωρίς contact και σημειώνεται στο silkscreen.

### 7.3 Κόστος και εργαλεία — planning class, όχι προσφορά αγοράς

| Επιλογή | Κόστος parts | Εργαλείο / εργασία | Κύριο trade-off |
|---|---|---|---|
| Latching IDC 2,54 mm | χαμηλό· δύο headers, δύο sockets και ribbon ανά link | απλή IDC πρέσα ή μέγγενη με παράλληλες σιαγόνες, continuity test κάθε conductor | οικονομικό και robust για board-to-board, ογκώδες για μεμονωμένους sensors |
| JST PA 2,0 mm | χαμηλό έως μέσο ανά harness | ratcheting crimper συμβατό με τα συγκεκριμένα terminals· γνήσιο applicator ακριβό, third-party θέλει pull-test | μικρό και θετικό latch, αλλά η ποιότητα εξαρτάται πολύ από το crimp |
| Micro-Fit 3.0 | μέσο, μεγαλύτερο PCB area | κατάλληλο Micro-Fit crimper ή έτοιμα pre-crimped leads | ισχυρό latch/service, μεγαλύτερο και ακριβότερο από PA |
| Pre-crimped leads/pigtails | υψηλότερο ανά καλώδιο, χαμηλότερο tooling risk | κόλληση/splice ή housing insertion, pull/continuity test | προτιμητέο για μικρό αριθμό harnesses αν δεν υπάρχει σωστό crimper |

Οι ακριβείς τιμές δεν παγώνουν στη Φάση 1. Η επιλογή πρέπει να γίνει μαζί με
διαθεσιμότητα contacts, replacement housings και κατάλληλο εργαλείο, όχι μόνο
με βάση το header unit price.

## 8. Προστασίες χαμηλού κόστους

| Προστασία | Baseline απαίτηση | Σημείωση / gate |
|---|---|---|
| Encoder series resistors | 47…100 Ω σε κάθε A/B, κοντά στο PCB connector | μειώνουν ringing/ESD current· η τελική τιμή επαληθεύεται στο μέγιστο encoder rate |
| Encoder RC option | footprint για DNP 470 pF…1 nF προς GND μετά τη series R | populate μόνο μετά από scope/noise test· να μη χαθούν pulses |
| IR input filtering | 100…330 Ω series και DNP 1…4,7 nF ανά D36/D37 | active-low timing/debounce επαληθεύεται με τα πραγματικά beams |
| ESD/TVS | low-capacitance, 5 V-compatible arrays σε όλα τα external signal groups | το return πηγαίνει με σύντομη διαδρομή στο connector GND, όχι μέσα από signal ground loop |
| I²C series option | 22…47 Ω DNP/0 Ω selectable σε SDA/SCL κοντά στον master-side connector | populate μόνο αν το harness ringing το απαιτεί |
| I²C pull-ups | DNP footprints προς το σωστό logic rail | το GY-521 αναφέρεται με 2,2 kΩ pull-ups· δεν προστίθενται τυφλά άλλα 2,2 kΩ. Μετριούνται και οι AS5600 pull-ups και η παράλληλη ισοδύναμη αντίσταση |
| Sensor 5V polyfuse | ξεχωριστό resettable PTC branch για external sensors, αρχικό class 0,25…0,50 A hold | τελικό rating μόνο μετά από μέτρηση steady/inrush current και source capacity |
| Decoupling | 100 nF ανά external module/connector group + bulk 220…470 µF στο sensor rail | short return paths· δεν αντικαθιστά decoupling πάνω στα modules |
| Power indication | 5V LED + 1…2,2 kΩ ανά ενεργό rail/source | LED μετά το fuse/protection, ώστε να δείχνει την πραγματική protected rail |
| Reverse/backfeed prevention | source-select ή mutually exclusive 0 Ω/jumper arrangement, σαφές silkscreen | Mega 5V και external 5V δεν ενώνονται ποτέ παράλληλα |
| Test points | κάθε Mega signal, κάθε external signal, 5V πριν/μετά fuse και GND ανά connector zone | labels ίδιοι με schematic/firmware· αρκετός χώρος για probe/ground clip |
| EN fail-safe | 2×10 kΩ ανά BTS στην driver side, ένα σε κάθε R_EN/L_EN | υποχρεωτικό ακόμη και όταν τα δύο EN οδηγούνται από ίδιο Mega pin |

Για long/off-board cables προβλέπεται ground conductor δίπλα στα κρίσιμα
signals, strain relief και connector-side shield/ESD return strategy. Δεν
γίνεται υπόθεση ότι ένα TVS διορθώνει κακή γείωση ή ανοιχτό E-stop power path.

## 9. Ανοιχτές ερωτήσεις πριν από schematic

1. **Υπάρχει διαθέσιμο crimp εργαλείο;** Αν ναι, για ποια ακριβώς οικογένεια
   και terminal part numbers; Αν όχι, προτιμώνται pre-crimped leads ή IDC όπου
   είναι πρακτικό.
2. Επιβεβαιώνεται η επιλογή B ή θέλει ο χρήστης φυσικό dry-fit shield πριν
   κλείσει η αρχιτεκτονική; Για την A χρειάζονται οι τέσσερις μετρήσεις της
   §6.1.
3. Ποια ρυθμισμένη πηγή τροφοδοτεί τελικά logic/sensors 5V και ποιο είναι το
   μετρημένο continuous/inrush load; Θα υπάρχει bench-only Mega-5V επιλογή;
4. Ποιο ακριβώς BLDC controller θα χρησιμοποιηθεί για κάθε D5065: ESC,
   ODrive ή άλλο; Ποια control, enable, fault, speed/current telemetry και
   encoder signals απαιτεί, και ποια από αυτά πρέπει να φτάνουν στο Mega;
5. Θα χρησιμοποιηθεί ο quadrature encoder του FIT0186; Αν ναι, ποιο από
   A8/A9 ή A10/A11 και με ποιο CPR/max edge rate;
6. Ποια Mega pins θα πάρουν τα δύο endpoint switches; Ποιο switch κόβει
   hardware R_EN και ποιο L_EN για κάθε φυσική φορά, αφού επαληθευτεί η φορά
   του actuator;
7. Θα δρομολογηθούν BTS #3 R_IS/L_IS; Αν ναι, ποια ADC pins, divider/filter,
   connector pins και calibration thresholds;
8. Το BTS #4 πρέπει να έχει πλήρως populated connector/protection στην πρώτη
   PCB ή μόνο reserved footprints/NC expansion;
9. Ποιο ακριβώς AS5600 breakout θα χρησιμοποιηθεί, σε ποια τάση, ποια R1 θα
   αφαιρεθεί και ποιες onboard pull-ups/level shifting έχει πραγματικά;
10. Επιβεβαιώνονται τα πραγματικά GY-521 labels και η σειρά harness
    `VCC,GND,SCL,SDA`; έχει το συγκεκριμένο module 2,2 kΩ pull-ups προς ποια
    rail;
11. Ποια ακριβώς entry/exit IR modules, connector tails και cable lengths θα
    χρησιμοποιηθούν; Χρειάζονται external pull-ups ή αρκούν module/internal
    pull-ups μετά από bench noise test;
12. Μέγιστα μήκη και routing όλων των encoder/I²C/IR harnesses δίπλα σε motor
    cables, ώστε να κλειδώσουν RC, TVS και ground pairing.
13. Πώς υλοποιείται εκτός PCB το φυσικό E-stop motor-power cut και ποιο
    βοηθητικό contact δίνει το D33 status;
14. Πριν freeze: να επιβεβαιωθούν σε bench το σημερινό D34 LED fault, οι
    τέσσερις wheel encoders, MPU6050 και το πρώτο drive test που αποτελούν το
    gate πριν από οποιαδήποτε παραγγελία PCB.

## 10. Stop condition Φάσης 1

Η Φάση 1 ολοκληρώνεται με αυτό το as-built netlist, τη σύγκριση A/B, την
πρόταση βυσμάτων/προστασιών και τις παραπάνω ανοιχτές ερωτήσεις. Δεν
δημιουργείται κανένα αρχείο KiCad, δεν επιλέγεται D5065 controller, δεν
γίνεται upload και δεν παραγγέλλεται PCB ή connector tooling. Η επόμενη φάση
αρχίζει μόνο μετά από απαντήσεις στα blocking interfaces και επιτυχή bench +
πρώτο drive-test gate.
