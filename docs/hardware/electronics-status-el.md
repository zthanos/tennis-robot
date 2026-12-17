# Tennis robot — Ηλεκτρονικά: κατάσταση δοκιμών (bench bring-up, χωρίς μοτέρ)

Τελευταία ενημέρωση: 2026-12-16 · branch `codex/shared-flywheel-intake-launcher`.
Ενημερώνεται μετά από κάθε συνεδρία πάγκου. Διαδικασία σταδίων 0/A/B/Γ:
[bench-bringup-no-motors-el.md](bench-bringup-no-motors-el.md). Καλωδίωση:
[drive-test-wiring-el.md](drive-test-wiring-el.md).

## Υλικό & πρόσβαση

- Arduino Mega 2560, firmware `arduino/motion/drive_test_mega/drive_test_mega.ino`,
  σειριακή 115200 baud, telemetry 20 Hz.
- Raspberry Pi 5 `tennisserver`, user `thanos`. Wi-Fi AP «TennisRobot» → Pi στο
  10.42.0.1 (κωδικός στο Pi: `~/field_wifi_credentials.txt`). SSH από PC:
  `ssh -o IdentityAgent=none -i ~/.ssh/id_pi thanos@10.42.0.1`. Με Ethernet:
  192.168.31.x (DHCP, αλλάζει).
- Mega στο Pi: `/dev/ttyACM0`. Το repo στο Pi **δεν** κάνει `git pull` — τα αρχεία
  πάνε με `rsync` από το PC.
- Upload firmware (στο Pi, αφού σταματήσει όποιο πρόγραμμα κρατά τη θύρα):

  ```bash
  arduino-cli compile --fqbn arduino:avr:mega arduino/motion/drive_test_mega
  arduino-cli upload -p /dev/ttyACM0 --fqbn arduino:avr:mega arduino/motion/drive_test_mega
  ```

- Τροφοδοτικό Pi: αντικαταστάθηκε κατά το P2-104, όπως και το καλώδιο OAK-D.
  OAK-D και C1 δοκιμάστηκαν μαζί απευθείας στο Pi στον πάγκο, με OAK-D
  σε USB3 `SUPER` / 5000M. Η ονομαστική ισχύς του νέου τροφοδοτικού δεν
  καταγράφηκε· η προηγούμενη εκκρεμότητα δεν αποτελεί πλέον blocker των
  συγκεκριμένων bench δοκιμών.

## P2-104 — Κονσόλα / αισθητήρες

- `tennis-robot-console.service`: **enabled στο boot**, θύρα **8081**.
- `tennis-robot-sensors.service`: installed, **disabled στο boot**· Start/Stop
  από τη σελίδα Sensors με polkit μόνο για αυτή την υπηρεσία και τον `thanos`.
  Οι αισθητήρες μένουν σταματημένοι μετά τις δοκιμές.
- Πλήρες launch 60 s: C1 **10,01 Hz / 720 σημεία**, RGB **29,93 Hz**,
  depth **30,59 Hz**, RGB/depth **640×480**. CPU συνολικά **35,90%** με
  snapshot, **23,59%** χωρίς. Ελάχιστα: **9,78 / 28,70 / 29,69 Hz**.
- UDP-only Fast DDS στην sensor service: αποφεύγει την εξάρτηση από shared
  memory που επηρεάζεται από το logind `RemoveIPC` μετά από SSH logout.
- Mega: αποσυνδεδεμένο στην τελική απογραφή. Ένας μόνο serial owner όταν
  συνδεθεί· τα panels έχουν exclusive access και το intake bench είναι legacy.
- Για αργότερα: αξιολόγηση **YOLO στο OAK-D / Myriad X** ώστε να μη
  προστεθεί CPU inference στο Pi, όπου ο adapter ήδη χρησιμοποιεί ~60%
  ενός πυρήνα. Το offload δεν αφαιρεί το κόστος του ίδιου του adapter.
  Εφαρμογή/έλεγχος της **ίδιας scoped UDP διόρθωσης στον brain** όταν γίνει
  υπηρεσία. Αυτές είναι εκκρεμότητες, όχι αλλαγές του παρόντος pipeline.

Μεθοδολογία, CPU ανά process και έλεγχοι:
[p2-104-pi-console-sensors-el.md](p2-104-pi-console-sensors-el.md).

## Pinout (Mega)

| Λειτουργία | Pin | Σύνδεση |
|---|---|---|
| START (διακόπτης NO: μπιπ μόνο όταν πατιέται) | D32 | D32 ↔ GND, εσωτερικό pull-up, debounce 50 ms |
| E-stop (επαφή NC: μπιπ όταν είναι ελεύθερο) | D33 | D33 ↔ GND· ανοιχτό = ESTOPPED |
| LED ARMED (μέσα στο START) | D34 | D34 → 470 Ω → LED+ · LED− → GND· ON μόνο σε ARMED |
| BTS αριστερά (LF+LR) | RPWM D5, LPWM D6, EN D30 | R_EN+L_EN ενωμένα, 10 kΩ pull-down στο καλώδιο |
| BTS δεξιά (RF+RR) | RPWM D9, LPWM D10, EN D31 | ίδιο |
| BTS #3 (tilt FIT0186) | D44/D45, EN D40 | — |
| BTS #4 (εφεδρικό) | D46/D11, EN D42 | — |
| Encoders A/B | LF D2/D22, LR D3/D23, RF D18/D24, RR D19/D25 | — |
| MPU6050 | I²C D20/D21, 0x68 | — |
| AS5600 (tilt) | I²C, 0x36 | πλάνο: αφαίρεση R1, DIR→GND |

- BTS: IS ασύνδετα, VCC 5 V, κοινό GND, B+ με ασφάλεια 20 A.
- Encoders: σύνδεση **κατά θέση, όχι χρώμα**: 1 M+, 2 M−, 3 GND, 4 5 V, 5 A, 6 B.
  Από πίσω, με τα καλώδια κάτω, η θέση 1 είναι αριστερά. Έλεγχος με 5 V / όριο
  30 mA πριν από την πρώτη τροφοδοσία. Τα εμπρός καλώδια περνούν **κάτω** από τη
  ράγα (εκεί πατά το πέλμα της αψίδας).
- E-stop YJ139-LAY37: το NC μπλοκ είναι τα δύο μαύρα. Έχει LED 12 V (X1/X2) —
  **ποτέ** στο Mega ή στα 5 V.

## Λογική firmware

- Καταστάσεις DISARMED / ARMED / ESTOPPED / FAULTED. Τηλεμετρία `T,...` με 24
  πεδία (σταθερή για `run_drive_test_pi.py`).
- Όπλιση: START (τοπικά, `OK,ARMED,BUTTON`) ή host `ARM`. Απαιτεί E-stop κλειστό
  **και** CPR > 0 (`CFG CPR x`). START πατημένο κατά την εκκίνηση αγνοείται.
- Host heartbeat (PING/CMD) κάθε < 300 ms όσο είναι ARMED, αλλιώς
  `FAULT,HOST_TIMEOUT`.

## Εργαλεία

- Σελίδα ελέγχου: στο Pi `cd ~/tennis-robot && python3 scripts/mega_buttons_panel.py`
  → `http://10.42.0.1:8083`. Στέλνει PING μόνο όσο είναι ανοιχτή σε browser·
  ορίζει `CFG CPR 1000` + `CFG PWM 0`, άρα οι έξοδοι μένουν μηδέν.
- CLI: `python3 scripts/bench_check_mega.py monitor --cpr 1` και
  `pwm --cpr X --pwm-ceiling ≤0.3`.

## Αποτελέσματα

| Ημ/νία | Έλεγχος | Αποτέλεσμα |
|---|---|---|
| 2026-11-09 | USB / ράγα 5 V | ✅ 4,9 V |
| 2026-11-11 | E-stop D33 | ✅ OK ελεύθερο / OPEN πατημένο· αρχική αποτυχία = Dupont χωρίς επαφή, το NO ζευγάρι απορρίφθηκε |
| 2026-11-11 | START D32 | ✅ `EVENT,START_PRESSED` → `OK,ARMED,BUTTON`· E-stop σε ARMED → ESTOPPED |
| 2026-11-11 | Firmware CMD/CFG/LIMIT | ✅ διορθώθηκε (a342ce1c, ανεβασμένο): το avr-libc `sscanf("%f")` δεν υποστηρίζεται, όλες έδιναν ERR,UNKNOWN· τώρα `parseFloats` με strtod. Επαληθεύτηκαν CFG CPR/PWM/ACCEL, LIMIT, CMD |
| 2026-11-11 | Scripts πάγκου | ✅ διορθώθηκαν: κολλούσαν στην πρώτη εντολή (μη διαβασμένη τηλεμετρία γέμιζε το 16U2) → `reset_input_buffer` + `write_timeout` |
| 2026-11-21 | Serial transport | ✅ 115200 baud + telemetry 20 Hz σε firmware/panel/CLI. `OK,CPR`, `OK,PWM`, 20 Hz, max loop gap 12,968 ms· παρατεταμένο heartbeat χωρίς `ERR` ή `FAULT`. Το `ERR,UNKNOWN` πλέον επιστρέφει και το άγνωστο payload. |
| 2026-11-22 | Ψευδές `HOST_TIMEOUT` μετά το ARM | ✅ διορθώθηκε underflow: το loop κρατούσε `nowMs` πριν από `serviceSerial()`/START, ενώ οι handlers μπορούσαν να γράψουν νεότερο `lastHostMs`. Νέο firmware επαναδιαβάζει `millis()` πριν τον έλεγχο timeout. ARM >15 s με πραγματικό browser polling, 20 Hz, χωρίς `FAULT`/`ERR`· τελικό `DISARMED`. |
| 2026-11-29 | Perfboard (as-built v5) — συνέχεια | ✅ 5V–GND χωρίς βραχυκύκλωμα, γειτονικά pins J1 χωρίς γεφυρώσεις, συνέχεια μόνο όπου πρέπει (έλεγχος χρήστη με πολύμετρο). Layout: `as-built/perfboard-drive-test-v5.json` |
| 2026-12-12 | Δοκιμές σε **breadboard** (Pi↔Mega USB, panel :8083) | ✅ Επικοινωνία σταθερή ~20 Hz. **E-stop D33** (NC→GND): απάτητο `OK`, πατημένο/αποσυνδεδεμένο `OPEN`/`ESTOPPED`, νέο ARM μετά την επαναφορά. **START D32** (NO→GND): οπλίζει· ARM/DISARM από το Pi OK. **LED D34** (470 Ω): ανάβει σε `ARMED`, σβήνει σε DISARM/E-stop — **το ανοιχτό θέμα LED έκλεισε**. |
| 2026-12-12 | Encoders ×4 (χέρι, χωρίς 12 V) | ✅ LF D2/D22, LR D3/D23, RF D18/D24, RR D19/D25 μετράνε και στις δύο φορές. Στον **RR χρειάστηκε αντιμετάθεση A/B** για σωστό πρόσημο. Κοινή σειρά βύσματος `A, B, 5V, GND`. CPR ανά στροφή τροχού: εκκρεμεί. |
| 2026-12-12 | MPU6050 | ⚠️ αναγνωρίζεται, `gz`≈0 σε ακινησία· εκκρεμεί η δοκιμή στροφής για πρόσημο. |
| 2026-12-12 | Perfboard as-built v5 | ❌ πιθανό πρόβλημα σε διαδρομή GND/σήματος ή κόλληση· οι επιτυχείς δοκιμές έγιναν σε breadboard. **Δεν ξαναφτιάχνεται:** η P2-100 βασίζεται στο επαληθευμένο pinout/firmware/breadboard, όχι στη φυσική καλωδίωση της perfboard. |
| 2026-12-17 | Τροφοδοσία Pi 5 + OAK-D-Lite + C1 | ❌ με το **power bank UGREEN** το Pi κάνει **επανεκκινήσεις** όταν ξεκινούν οι αισθητήρες· ✅ με το επίσημο **τροφοδοτικό 27 W (5 V/5 A)** δουλεύουν. Αιτία: χωρίς προφίλ 5 V/5 A το Pi 5 περιορίζει τα USB στα 600 mA, ενώ OAK + C1 θέλουν ~1–1,2 A. Για το ρομπότ: μετατροπέας DC-DC από την Parkside, 5 V / ≥5 A. |

## Ανοιχτά (σειρά προτεραιότητας)

1. MPU6050: στροφή με το χέρι → πρόσημο `gz` (αριστερά = θετικό).
2. Στάδιο B: λογική BTS7960 D5/D6/D30 και D9/D10/D31 (χωρίς 12 V).
3. Στάδιο Γ: έξοδοι BTS στα 12 V με όριο ρεύματος, χωρίς μοτέρ.
4. Ένα μοτέρ με τροχό στον αέρα (PWM ≤ 0,3), μετά και τα 4· CPR ανά στροφή τροχού.
5. AS5600 (δοκιμή R1/VDD).
6. ~~Παραγγελία PCB P2-100~~ — παραγγέλθηκε 2026-12-15 (JLC W2026121515355474).
7. Τροφοδοσία Pi στο ρομπότ: μετατροπέας DC-DC Parkside → 5 V / ≥5 A (USB-C με προφίλ Pi 5 ή GPIO 5V + `usb_max_current_enable=1`)· αγορά μαζί με την μπαταρία πριν το drive test. Το power bank **δεν** αρκεί για OAK + C1.

Σημείωση PCB: η αντιμετάθεση A/B του RR να **μην** «παγώσει» ως διαφορετική καλωδίωση ανά τροχό· όλα τα
encoders ίδια στην PCB και η φορά ανά τροχό ως ρύθμιση firmware.

## Κανόνες

- Αλλαγές firmware μόνο με έγκριση του χρήστη· commit/push μετά από επαλήθευση.
- Χωρίς μοτέρ: PWM ceiling ≤ 0,3. Καλώδια αλλάζουν μόνο με το USB βγαλμένο.
