# Τι διαφέρει από το αναμενόμενο

Η Φάση 2 έκλεισε μόνο την άκρη του καλωδίου πάνω στην κύρια P2-100: το J1
είναι latching IDC 2×25, αλλά το Arduino Mega 2560 έχει τα απαιτούμενα signals
μοιρασμένα σε έξι φυσικά header blocks. Αν η άλλη άκρη του ribbon κατέληγε σε
μεμονωμένα Dupont, το κύριο σημείο αποσύνδεσης θα έμενε ακριβώς εκεί που
προσπαθεί να το εξαλείψει η νέα PCB.

Η Φάση 2b προσθέτει, στο ίδιο `hardware/pcb/p2-100/` project, ξεχωριστό
connector-only schematic για **Mega adapter**: μικρή shield-style PCB που
κουμπώνει στα απαιτούμενα Mega headers, στερεώνεται στις οπές του Mega και
φέρει το δεύτερο keyed/latching IDC 2×25. Η ηλεκτρική αντιστοίχιση J1 είναι
1:1. Δεν δημιουργείται layout ή παραγγελία.

# P2-100 — Φάση 2b: Mega adapter, μόνο σχηματικό

## 1. Παραδοτέα και αποτέλεσμα

Προστέθηκαν:

- `p2-100-mega-adapter.kicad_sch` — δεύτερο schematic στο ίδιο project·
- `p2-100-mega-adapter.net` — KiCad s-expression netlist·
- `p2-100-mega-adapter-schematic.pdf` — μία σελίδα A3·
- `p2-100-mega-adapter-erc.rpt` — **0 errors, 0 warnings**·
- `p2-100-mega-adapter.kicad_sym` — project-local connector symbols.

Δεν υπάρχει `p2-100-mega-adapter.kicad_pcb`. Δεν προστέθηκε hierarchical
active circuitry στην κύρια PCB και δεν άλλαξε κανένα net της Φάσης 2.

## 2. Η προτεινόμενη Mega adapter

Η adapter είναι partial Mega shield: χρησιμοποιεί μόνο τα blocks που
χρειάζονται από το J1. Στην κάτω πλευρά προβλέπονται 2,54 mm **male shield
headers με μακρύ downward mating tail**, επειδή τα headers του Mega είναι
female. Τα ακριβή mating length και plastic-body height θα επιλεγούν στη
φάση layout μετά από μέτρηση του πραγματικού Mega· δεν επιτρέπεται generic
Dupont pin ως τελικό μηχανικό part.

| Ref | Mega physical block | Χρήση |
|---|---|---|
| J101 | 1×8, D0…D7 | D2, D3, D5, D6, D7 |
| J102 | 1×10, D8…D13, GND, AREF, SDA, SCL | D8, D9, D10, D11· τα duplicate SDA/SCL μένουν NC |
| J103 | 1×8 communication, D14…D21 | D14, D15, D18, D19, D20/SDA, D21/SCL |
| J104/J105 | οι δύο σειρές του 2×18 D22…D53 | όλα τα χρησιμοποιούμενα D22…D53· τα τέσσερα auxiliary power contacts μένουν NC μέχρι footprint verification |
| J106 | 1×8 POWER | 5 V και τα δύο GND· IOREF/NC/RESET/3V3/VIN μένουν NC |
| J1 | keyed/latching IDC 2×25 | ίδια αρίθμηση, pin 1 και nets με το J1 της κύριας PCB |

Η φυσική σειρά των blocks βασίζεται στο επίσημο pinout του Arduino Mega 2560
Rev3 και επαληθεύεται ξανά στο footprint πριν από layout:
[Arduino Mega 2560 Rev3 full pinout](https://docs.arduino.cc/resources/pinouts/A000067-full-pinout.pdf).

Δεν υπάρχουν resistors, capacitors, buffers ή protection devices πάνω στην
adapter. Τα protections παραμένουν στην κύρια P2-100. Τα προαιρετικά test
points παραλείφθηκαν για ελάχιστο ύψος, κόστος και κίνδυνο λάθους. Στη φάση
layout μπορούν να προστεθούν μόνο exposed copper probe pads χωρίς ξεχωριστά
εξαρτήματα, αν υπάρχει χώρος.

## 3. J1 1:1 αντιστοίχιση

| J1 | Net | Mega adapter contact |
|---:|---|---|
| 1 | `START_ARM_D32` | J104/6, D32 |
| 2 | `ESTOP_STATUS_D33` | J105/6, D33 |
| 3 | `ENC_LF_A_D2_MCU` | J101/3, D2 |
| 4 | `ENC_LF_B_D22_MCU` | J104/1, D22 |
| 5 | `ENC_LR_A_D3_MCU` | J101/4, D3 |
| 6 | `ENC_LR_B_D23_MCU` | J105/1, D23 |
| 7 | `ENC_RR_A_D19_MCU` | J103/6, D19 |
| 8 | `ENC_RR_B_D25_MCU` | J105/2, D25 |
| 9 | `ENC_RF_A_D18_MCU` | J103/5, D18 |
| 10 | `ENC_RF_B_D24_MCU` | J104/2, D24 |
| 11 | `DRIVE_L_RPWM_D5` | J101/6, D5 |
| 12 | `DRIVE_L_LPWM_D6` | J101/7, D6 |
| 13 | `DRIVE_L_EN_D30` | J104/5, D30 |
| 14 | `DRIVE_R_RPWM_D9` | J102/2, D9 |
| 15 | `DRIVE_R_LPWM_D10` | J102/3, D10 |
| 16 | `I2C_SDA_D20_MCU` | J103/7, D20/SDA |
| 17 | `I2C_SCL_D21_MCU` | J103/8, D21/SCL |
| 18 | `MEGA_5V` | J106/5, 5V |
| 19 | `ARMED_LED_D34_RAW` | J104/7, D34 |
| 20 | `GND` | J106/6 και J106/7, GND/GND |
| 21 | `DRIVE_R_EN_D31` | J105/5, D31 |
| 22 | `TILT_RPWM_D44` | J104/12, D44 |
| 23 | `TILT_LPWM_D45` | J105/12, D45 |
| 24 | `TILT_EN_D40` | J104/10, D40 |
| 25 | `IR_ENTRY_D36_MCU` | J104/8, D36 |
| 26 | `IR_EXIT_D37_MCU` | J105/8, D37 |
| 27 | `FLYWHEEL_UART_TX_D14` | J103/1, D14/TX3 |
| 28 | `FLYWHEEL_UART_RX_D15` | J103/2, D15/RX3 |
| 29 | `FLYWHEEL_PWM1_D7` | J101/8, D7 |
| 30 | `FLYWHEEL_PWM2_D8` | J102/1, D8 |
| 31 | `FLYWHEEL_GPIO1_D26` | J104/3, D26 |
| 32 | `FLYWHEEL_GPIO2_D27` | J105/3, D27 |
| 33 | `BTS4_RPWM_D46_RSV` | J104/13, D46 — reserved/DNP στην κύρια PCB |
| 34 | `BTS4_LPWM_D11_RSV` | J102/4, D11 — reserved/DNP στην κύρια PCB |
| 35 | `BTS4_EN_D42_RSV` | J104/11, D42 — reserved/DNP στην κύρια PCB |
| 36…50 | NC | NC |

Η exported netlist συγκρίθηκε μηχανικά με την `p2-100.net`: **50/50 J1
positions συμφωνούν**, συμπεριλαμβανομένων των NC 36…50. Η χρήση δύο Mega GND
contacts στο J106 είναι σκόπιμη μηχανική/ηλεκτρική redundancy πάνω στο ίδιο
J1/20 net· δεν δημιουργεί δεύτερο cable conductor ή νέο ground domain.

## 4. Στερέωση έναντι κραδασμών

Τα Mega headers δεν είναι μηχανικός σφιγκτήρας. Στη μελλοντική adapter PCB
απαιτούνται:

1. οπές ευθυγραμμισμένες με το επίσημο Mega shield-hole pattern·
2. τουλάχιστον δύο διαγώνια M3 nylon standoffs/βίδες μεταξύ Mega-case/Mega και
   adapter· προτιμώνται τέσσερα όπου δεν συγκρούονται με USB/power jack·
3. latching ejectors στο IDC και ribbon strain relief προς το rear cable
   channel·
4. καμία δύναμη αφαίρεσης του IDC να μη μεταφέρεται στα Mega headers· το
   χέρι/εργαλείο πρέπει να αντιστηρίζει την adapter κατά το service.

Οι υπάρχουσες οπές της ακρυλικής θήκης είναι μετρημένες 4 mm και το carrier
χρησιμοποιεί cross-slots. Αυτό δεν αποδεικνύει ότι όλες συμπίπτουν με τις
τυπικές shield holes. Το ακριβές hole choice χρειάζεται physical overlay ή
χαρτί 1:1 πριν από layout.

## 5. Έλεγχος χώρου από φωτογραφίες και P2-97 CAD

### 5.1 Τι αποδεικνύουν οι φωτογραφίες

- Τα D0…D13, D14…D21, D22…D53 και POWER headers είναι ανοικτά και προσβάσιμα
  κατακόρυφα. Δεν υπάρχει ακρυλικό επάνω καπάκι που να καλύπτει τις υποδοχές.
- Οι σημερινές μεμονωμένες Dupont φαίνονται χωρίς strain relief και μπορούν
  να φορτίζουν πλευρικά τις επαφές· αυτό επιβεβαιώνει τον failure mode της
  Φάσης 2b.
- USB-B και barrel jack παραμένουν προσβάσιμα από το service edge, αρκεί η
  adapter να μη συνεχιστεί πέρα από το Mega/shield outline.
- Η μακριά διάσταση 110 mm είναι η λογική κατεύθυνση για right-angle IDC και
  ribbon exit. Ένα 2×25 body τοποθετημένο εγκάρσια στη διάσταση 60 mm είναι
  κακή αρχική επιλογή.

Οι φωτογραφίες **δεν** δίνουν αξιόπιστη κλίμακα για header engagement,
adapter-to-Mega gap, IDC body height ή cable bend radius.

### 5.2 Τι λέει το τεκμηριωμένο envelope

Το repository δίνει ακρυλική θήκη `60×110 mm`, παλιό συνολικό envelope περίπου
`22 mm`, carrier clear `66×116 mm` και διαδοχικά P2-97 tray datums ανά περίπου
`26 mm`. Άρα το σημερινό nominal κατακόρυφο περιθώριο είναι μόνο:

```text
26 mm tray pitch − 22 mm Mega/case envelope ≈ 4 mm
```

Σε 4 mm δεν χωρούν adapter PCB 1,6 mm, σώμα mating header, latching IDC και
cable/service clearance. Συνεπώς η Mega adapter είναι **ηλεκτρικά
εγκεκριμένη αλλά μηχανικά NOT FIT-APPROVED** στο σημερινό τριπλό pitch.

### 5.3 Προτιμώμενη μηχανική λύση για τη φάση layout

1. Mega στο χαμηλότερο logic carrier και δέσμευση **δύο tray intervals** για
   Mega + adapter, δηλαδή αφαίρεση/παράλειψη του αμέσως επάνω carrier.
2. Right-angle latching IDC παράλληλα στη διάσταση 110 mm, με ribbon προς το
   ανοικτό rear cable channel.
3. Η κύρια P2-100 μένει στο `p297_perf_carrier`. Το τρίτο logic item που χάνει
   τη μεσαία θέση πρέπει να μετακινηθεί μόνο αφού γίνει συνολικό P2-97 tray
   allocation· δεν υποτίθεται εδώ νέα θέση.

Εναλλακτική, αν πρέπει να διατηρηθούν και τα τρία tray datums: νέο upper
carrier με **τοπικό παράθυρο** πάνω από τα Mega headers/IDC και ενισχυμένο
περιμετρικό frame. Αυτό αλλάζει το carrier, απαιτεί νέο interference check
με το PCB του επάνω tray και δεν επιτρέπεται να κοπεί ad hoc μετά την
εκτύπωση. Η απλή αφαίρεση ακρυλικού δεν αρκεί και αφήνει το Mega απροστάτευτο.

Πριν από layout απαιτούνται τρεις μετρήσεις με παχύμετρο:

- carrier datum → κορυφή Mega female headers·
- επιλεγμένο male-header seating plane → επάνω επιφάνεια adapter PCB·
- συνολικό ύψος/μήκος right-angle IDC μαζί με το πραγματικό ribbon bend.

## 6. Panel και κοινή μελλοντική παραγγελία

Η adapter και η κύρια PCB μπορούν να μπουν σε κοινό fabrication panel στη
φάση layout, με mouse-bites/V-score μόνο αφού είναι γνωστοί οι κανόνες του
κατασκευαστή, τα πραγματικά outlines και οι keep-outs. Δεν δημιουργείται panel
τώρα. Η κοινή παραγγελία δεν δικαιολογεί πρόωρο layout ούτε αλλαγή του
bench/drive-test gate.

## 7. Επαλήθευση και stop condition

Εκτελέστηκαν με `kicad-cli 9.0.8`:

```text
kicad-cli sch erc --exit-code-violations \
  -o p2-100-mega-adapter-erc.rpt p2-100-mega-adapter.kicad_sch
kicad-cli sch export pdf \
  -o p2-100-mega-adapter-schematic.pdf p2-100-mega-adapter.kicad_sch
kicad-cli sch export netlist --format kicadsexpr \
  -o p2-100-mega-adapter.net p2-100-mega-adapter.kicad_sch
```

Αποτέλεσμα: **0 errors, 0 warnings**. Το A3 PDF ελέγχθηκε οπτικά χωρίς
clipping ή επικαλύψεις. Η κύρια P2-100 και η adapter παραμένουν schematic-only.

**ΣΤΑΜΑΤΑ εδώ:** κανένα layout, panel, Gerber, upload ή παραγγελία. PCB και
connectors παραγγέλλονται μόνο μετά από continuity/polarity bench validation,
φυσικό fit check και επιτυχές πρώτο drive test.

## 8. Μετρήσεις χρήστη (2026-11-29, παχύμετρο)

| Μέγεθος | Τιμή | Σχόλιο |
|---|---:|---|
| Mega με ακρυλική θήκη, συνολικό ύψος | 16 mm | το παλιό CAD envelope είχε 22 mm |
| Ίδιο, στο σημείο του USB-B | 18 mm | τοπικό μέγιστο |
| Headers του Mega | 7 mm | ύψος θηλυκών headers |
| ~~Ελεύθερο ύψος ανάμεσα σε trays στο τυπωμένο logic box~~ | ~~~15 mm~~ | **ΑΚΥΡΟ (χρήστης, 2026-11-30):** μετρήθηκε χωρίς τυπωμένους carriers, δεν αντιστοιχεί σε tray interval. Ισχύει το CAD (ράγες +10/+38/+66) μέχρι φυσικό fit με τυπωμένο `p297_mega_carrier` |

Εκτίμηση για τη φάση layout: adapter πάνω από τα headers ≈ 2,5 mm (spacer male header) + 1,6 mm PCB + ~9 mm
right-angle latching IDC ≈ **~13 mm** → συνολικά ~29–31 mm από το carrier. Δεν χωρά σε ένα διάστημα (CAD: ράγα +10 → σώμα μεσαίας ράγας ~Z34,5, δηλ. ~18 mm πάνω από carrier)·
χωρά σε δύο διαστήματα (~15 + 26 mm) ή στο **επάνω tray με χρήση του όγκου του panel_collar** — να ελεγχθεί
στο CAD (ribs/L-beam του panel, καλώδιο USB-B).
