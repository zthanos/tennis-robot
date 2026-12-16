# Ελεγκτές για 2× ODrive D5065 — καταγραφή επιλογών (2026-12-16)

Κατάσταση: **μόνο καταγραφή, τίποτα δεν έχει αγοραστεί**. Τροφοδοσία-στόχος: Parkside X20V
Team (18–21 V). Η απόφαση ελεγκτή κλειδώνει στο P2-106a, μαζί με το πάγωμα της μονάδας P2-40.

## Μοτέρ: ODrive D5065 270KV (επίσημες πηγές)

| Μέγεθος | Τιμή | Πηγή |
|---|---|---|
| KV | 270 RPM/V | [ODrive Motors](https://docs.odriverobotics.com/v/latest/hardware/odrive-motors.html) |
| Kt | 0,031 Nm/A | ίδια |
| Ζεύγη πόλων | 7 (12N14P) | [shop D5065](https://shop.odriverobotics.com/products/odrive-custom-motor-d5065) |
| Αντίσταση / επαγωγή φάσης | 39 mΩ / 16 µH | ODrive Motors |
| Ρεύμα συνεχές | 45 A (ελεύθερος αέρας), 65 A (με αερισμό) | ODrive Motors |
| Ρεύμα αιχμής | 85 A για 3 s | ODrive Motors |
| Άξονες | κύριος 8 mm με flat, δευτερεύων 8 mm (για encoder AMT-212/102) | shop D5065 |
| Θερμίστορ | NTC 10k 1% 3435 | shop D5065 |
| Φάσεις | bullet 4 mm | shop D5065 |
| Τιμή | 89 USD (US shop, πιθανή επιβάρυνση δασμών) | shop D5065 |

**Λείπουν από τις επίσημες σελίδες:** εξωτερική διάμετρος, μήκος, μήκη αξόνων, μοτίβο οπών
στήριξης και μάζα. Πιθανές πηγές: οι εικόνες-σχέδια στη σελίδα του shop και το
[ODrive Motor Guide](https://docs.google.com/spreadsheets/d/12vzz7XVEK6YNIOqH0jAz51F5VUpc-lJEs3mmkWP1H4Y).
**Δεν τα συμπληρώνουμε από μνήμη.**

Πρόχειρος έλεγχος στροφών: 270 KV × ~18–21 V ≈ 4 900–5 700 RPM χωρίς φορτίο (θεωρητικό άνω
όριο). Περιφερειακή ταχύτητα τροχού D200: ~51–60 m/s. Αρκετό περιθώριο για εκτόξευση μπάλας.

## Επιλογές ελεγκτή (ένας ανά μοτέρ)

| | **ODrive S1** | **mjbots moteus r4.11** | **Flipsky Mini FSESC 6.7 PRO 70A (VESC)** |
|---|---|---|---|
| Τάση DC | 12–48 V (50,5 V max) | 10–44 V | 8–60 V (ασφαλές 4–12S) |
| Ρεύμα | 20 A ελεύθερος αέρας / 40 A με heat spreader, αιχμή 40–80 A | αιχμή 100 A· συνεχές ~10–32 A ανάλογα την ψύξη (ασυνεπείς πηγές) | 70 A (κατασκευαστής) |
| Διαστάσεις / μάζα | 66×50 mm, 35 g (55 g με screw terminals) | 46×53 mm, 14,2 g | 67×39×18,7 mm με ψύκτρα, ~40 g |
| Encoder | **onboard MA702** (μαγνήτης στον πίσω άξονα), + sensorless speed control | onboard μαγνητικός encoder | sensorless FOC (VESC), προαιρετικά Hall |
| Έλεγχος | USB, **UART (isolated)**, **PWM**, STEP/DIR, analog, **CAN 2.0B 1 Mbps** | **μόνο CAN-FD** (θέλει fdcanusb ή CAN-FD HAT) | **PPM (servo PWM)**, **UART**, **CAN** (VESC CAN forwarding) |
| Ειδικά | brake chopper onboard + αντίσταση 2 Ω/50 W· ξεχωριστή αντίσταση ανά S1· **USB και DC όχι ταυτόχρονα χωρίς USB isolator**· μέγιστη ηλεκτρική συχνότητα 700 Hz → **6 000 RPM** για 7 ζεύγη πόλων | πολύ μικρό· CAN-FD μόνο | φθηνό· αναφορά χρήστη για αναξιόπιστο UART σε 6.7 Pro Mini (μη επιβεβαιωμένη) |
| Τιμή (×1) | 149 USD + heat spreader (ξεχωριστά) | ~59–79 USD (retailer) | ~74 USD |
| Πηγές | [S1 datasheet](https://docs.odriverobotics.com/v/latest/hardware/s1-datasheet.html), [shop S1](https://shop.odriverobotics.com/products/odrive-s1), [σύγκριση](https://docs.odriverobotics.com/v/latest/hardware/odrive-comparison.html) | [moteus hardware](https://mjbots.github.io/moteus/reference/hardware), [reach.dog](https://reach.dog/shop/mjbots-robotic-systems/products/moteus-r4-11) | [Flipsky Mini 6.7 PRO](https://flipsky.net/products/mini-fsesc6-7-pro-70a) |

### Φθηνή επιλογή διπλού άξονα: Makerbase MKS XDrive / ODrive 3.6 56V (clone)

Απόφαση χρήστη 2026-12-16: το ODrive S1 (149 USD/τεμ.) **απορρίπτεται λόγω κόστους**. **Προτιμώμενος ελεγκτής: 1× MKS XDrive 3.6 56V (διπλού άξονα)** για τα δύο D5065· το XDrive Mini (μονού άξονα) απορρίφθηκε επειδή δύο πλακέτες δεν χωρούν σε ένα UART της J30 και η μέγιστη τάση του είναι ασαφής (28/56 V). Αγορά μετά το drive test, μαζί με τα D5065 και brake resistor.

| | Makerbase MKS XDrive 3.6 56V (ODrive v3.6 clone) |
|---|---|
| Άξονες | **2 σε μία πλακέτα** (και τα δύο D5065) |
| Διαστάσεις | **140 × 50 mm** (Kamami, μέσω χρήστη 2026-12-16)· ύψος **~20–25 mm εκτίμηση** λόγω κλεμών/πυκνωτών — όχι μέτρηση· οπές στήριξης και μάζα: άγνωστα (Makerbase manual ή μέτρηση στην παραλαβή) |
| Τάση / ρεύμα | 12–56 V, ~50–60 A συνεχές, 120 A αιχμή (στοιχεία πωλητών, ασυνεπή) |
| Έλεγχος | USB, **UART (και οι δύο άξονες σε ένα UART)**, PWM, CAN, STEP/DIR |
| Firmware | legacy ODrive v0.5.x (ανοιχτό λογισμικό, το επίσημο v3.6 είναι NRND) |
| Encoder | εξωτερικοί (ABZ/Hall/SPI) ή sensorless velocity mode |
| Τιμή | **Kamami (PL, ΕΕ): 112,01 € με ΦΠΑ / 91,07 € χωρίς**, 35 σε απόθεμα, αποστολή 24 h (screenshot χρήστη 2026-12-16, ID 1187442, EAN 5906623467075)· άλλοι πωλητές ~57–70 € (μεγάλη διακύμανση έως 249 USD — έλεγχος μοντέλου/πωλητή) |
| Κίνδυνοι | clone με ασυνεπή specs ανά πωλητή· το «Mini» είναι διαφορετικό (μονός άξονας, μία πηγή λέει 28 V max)· μία πλακέτα = κοινό σημείο αστοχίας· χρειάζεται brake resistor |
| Πηγές | [Makerbase XDrive3.6 manual](https://manuals.plus/ae/1005007495795042), [kamami ODrive3.6 56V](https://kamami.pl/en/esc-40-79-a/1187442-makerbase-odrive36-2-channel-esc-controller-for-56v-60a-brushless-motors.html), [OnBuy](https://www.onbuy.com/ie/p/odrive36-56v-foc-bldc-servo-dual-motor-controller-stm32f4-support-multiple-encoder-odrive36-motor-control-board-12-56v~p236218280/), [ODrive v3.6 NRND](https://eu.odriverobotics.com/shop/odrive-v36) |

Ταιριάζει στη J30 χωρίς πρόσθετο υλικό: **ένα UART από το Mega ελέγχει και διαβάζει και τα
δύο flywheels**. Εναλλακτικά 2× VESC (~70–75 USD/τεμ.) με UART + CAN forwarding.

## Διασύνδεση με το ρομπότ (P2-100)

Η J30 FLYWHEEL_EXP δίνει **ένα** UART (Serial3, D14/D15), **δύο** PWM (D7/D8) και δύο GPIO
(D26/D27). Το Serial1 (D18/D19) είναι πιασμένο από τους encoders RF/RR και το Serial2 (D16/D17)
δεν βγαίνει στο ribbon.

- **Δύο ελεγκτές σε ένα UART δεν γίνεται απευθείας** (point-to-point).
- **PWM D7/D8, ένα ανά ελεγκτή:** απλό, ανεξάρτητο· αλλά χωρίς ανάδραση στροφών προς το Mega.
- **VESC:** UART από το Mega στον πρώτο VESC και **CAN forwarding** στον δεύτερο → ένας
  δίαυλος με ανάδραση, ταιριάζει στη J30.
- **ODrive S1 / moteus:** ο φυσικός δρόμος για δύο άξονες είναι **CAN** από το **Pi**
  (USB-CAN ή CAN HAT· για moteus CAN-FD). Τότε ο έλεγχος flywheel περνά στο Pi/ROS και η J30
  μένει για enable/E-stop σήματα.
- Σε κάθε περίπτωση: το **E-stop** πρέπει να κόβει και τους ελεγκτές flywheel (enable ή ισχύ).

## Ανοιχτά για το P2-106a

1. Διαστάσεις, μάζα και μοτίβο οπών του D5065 από το επίσημο σχέδιο.
2. Επιλογή ελεγκτή και διαύλου (PWM / UART+CAN forwarding / CAN από το Pi).
3. Θέση των ελεγκτών (πάνω στη μονάδα ή σταθερά, με καλώδια φάσεων μέσα από το service loop),
   ψύξη και μάζα στη ροπή του tilt.
4. Εκκίνηση από ακινησία: sensorless (VESC) ή με onboard encoder (S1, moteus).
