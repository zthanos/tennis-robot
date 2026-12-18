τι διαφέρει από το αναμενόμενο

# P2-108a — απογραφή και πλάνο tilt πριν από CAD

Η τιμή **8 N·m δεν είναι όριο του FIT0186, του Tr8, του KFL08 ή του
GT2**. Είναι ιστορικό design load case της τυπωμένης διαδρομής φορτίου
αψίδα–crown–stop. Με τη νέα P2-40 η ονομαστική ροπή είναι ήδη 8,27 N·m και
το εγκεκριμένο 1,5× case είναι 12,41 N·m. Επομένως τα παλιά tilt STL δεν
επιτρέπεται να επαναχρησιμοποιηθούν ως released σχέδιο και η αντιστάθμιση
δεν υποκαθιστά νέο stop/arch screen στα 12,41 N·m.

Δεύτερη διαφορά: το P2-93g candidate δεν είναι καθαρή ενεργή βάση για νέο
CAD. Η αλυσίδα του φτάνει στα `p253-transition-active.scad` και
`p271-basket-interface-active.scad`, τα οποία είναι ρητά **CONTEXT ONLY**.
Επιπλέον τα foot/crown/crossbar-end του P2-93g θα αντικαθιστούσαν ήδη
τυπωμένα και παγωμένα μέρη της αψίδας. Το P2-108 πρέπει να ξεκινήσει από
νέο source, μόνο με τις πραγματικές υπάρχουσες διεπαφές της αψίδας και τη
νέα P2-40.

Τρίτη διαφορά: το J23 της P2-100 Rev1 δεν μεταφέρει `R_IS/L_IS`. Το current
limit του εργαστηριακού τροφοδοτικού είναι η κύρια προστασία του bench.
Η ανάγνωση `IS` απαιτεί προσωρινή απευθείας καλωδίωση σε ελεύθετα ADC και
βαθμονόμηση· δεν πρέπει να θεωρηθεί υπάρχουσα λειτουργία του harness.

## 1. Κατάσταση CAD και επιτρεπτή βάση

| Αρχείο / σύνολο | Τρέχουσα κατάσταση | Χρήση στο P2-108 |
|---|---|---|
| `cad/arch-tilt-p293/p293g-tilt-candidate.scad` | ενεργό candidate source, όχι release | απογραφή/ιστορική κινηματική μόνο· όχι import στο νέο source |
| `cad/arch-tilt-p293/export-p293g-candidate.sh` | ενεργός exporter candidate | δεν εξάγεται τίποτε σε αυτό το βήμα |
| outputs του P2-93g σε `cad/arch-tilt-p293/print-arch/foot_L/R.stl`, `crown_L/R.stl`, `crossbar_end_L/R.stl` | FIT-CHECK, χωρίς proof-load· τα paths ανήκουν στο τρέχον print inventory | **δεν ξαναεξάγονται/αλλάζουν**: ο exporter θα έγραφε πάνω σε παγωμένα τυπωμένα μέρη άγνωστης ακριβούς revision |
| `cad/arch-tilt-p293/parked-tilt/console_inboard_x1.stl`, `console_outboard_x1.stl`, `cradle_x1.stl`, `float_cap_x1.stl`, `nut_trunnion_x1.stl`, `nut_arm_x1.stl` | PARKED/FIT-CHECK | γεωμετρική αναφορά μόνο· εξαρτώνται από την παλιά moving module |
| `cad/arch-tilt-p293/p293d-arch-candidate.scad` και `p293-arch-tilt-release.scad` | διατηρούμενες πηγές παλιάς αψίδας | όχι datum για νέο tilt· η δεύτερη εισάγει CONTEXT ONLY interfaces |
| `cad/arch-tilt-p293/stl/tilt_stop.stl`, `tilt_fit0186_carrier.stl`, `tilt_kfl08_base.stl`, `tilt_nut_carriage.stl`, `tilt_as5600_pod.stl`, `tilt_as5600_cover.stl` | FIT-CHECK/raw P2-93b, όχι physical PASS | inventory μόνο· stops και AS5600 παραμένουν ανοικτά |
| `cad/arch-tilt-p293/P2-93h-analysis.md`, `p293h-baseline.py` | PARKED analysis | κριτήρια και προειδοποιήσεις, όχι solids |
| `cad/shared-flywheel-p240/p240-datums-coupons.scad`, `p240-tilt-mass.py` και `p240-tilt-mass-results.json` | ενεργά P2-106b datums/coupons και SCREEN_ONLY mass model· δεν υπάρχει ακόμη πλήρες moving-module source | η μόνη νέα P2-40 βάση όταν αρχίσει το CAD, με ρητή διάκριση frozen datum από mass estimate |
| `cad/arch-tilt-p293/p299g-sensor-beam.scad` και η πραγματική αψίδα | ενεργό/FIT-CHECK και φυσική διεπαφή | παγωμένα· επιτρέπονται μόνο υπάρχουσες οπές/lands |

Το P2-93h δεν έχει released fixed-pivot cassette, stops/strikers ή τελική
βάση AS5600. Αυτά εξαρτώνται από το πραγματικό pivot/trunnion της νέας
P2-40. Η έκδοση των ήδη τυπωμένων arch feet πρέπει επίσης να επιβεβαιωθεί
από τον χρήστη, αλλά καμία λύση P2-108 δεν θα απαιτήσει αλλαγή τους.

**Κανόνας νέου source:** κανένα import από `archive/`, κανένα import από
CONTEXT ONLY και κανένα import από `p293g-tilt-candidate.scad`. Θα
αναπαραχθούν μόνο μετρημένες/ενεργές interfaces, με traceability προς το
P2-106b και το παγωμένο assembly.

## 2. Υλικά και αγορές

### Διαθέσιμα

| Υλικό | Ποσότητα | Κατάσταση / χρήση |
|---|---:|---|
| FIT0186 12 V | 2 | 1 δοκιμή + 1 εφεδρικό |
| Tr8×2, 200 mm + anti-backlash nut G14 | 1+1 | το 200 mm είναι μικρό για την ιστορική απαίτηση ≥218 mm και το nominal cut 262,3 mm |
| KFL08 G15 | 1 | πραγματικές ανοχές και αξονική ικανότητα προς μέτρηση |
| GT2 20T bore 6 / bore 8 + GT2-160 belts | 1+1 / 2 | fit, belt tension και retention προς δοκιμή |
| AS5600 AZ1 + μαγνήτης | διαθέσιμα | sensor bench πρώτα, χωρίς OTP programming |
| Microswitch G19 | 5 | 2 limits + εφεδρικά |
| G20 12 V / 3 A | 1 | για το ρομπότ μετά το bench· όχι ανάμεσα στο lab PSU και το μοτέρ |
| BTS7960 #3 | 1 | tilt driver |
| Lab PSU CV/CC 30 V / 10 A | 1 | κύρια bench προστασία |

### Αγορά πριν από πλήρες ομοίωμα

1. Tr8×2, lead 2 mm, **300 mm**, ένα τεμάχιο. Το 200 mm μένει για coupon ή
   εφεδρικό, δεν κόβεται πριν κλειδώσει η κινηματική.
2. 608ZZ 8×22×7, ένα, μόνο αν το νέο axial stack το απαιτήσει.
3. Steel sleeves OD8/ID4,3: L5 ×4 και L8 ×4, και ροδέλες rail
   OD14/ID4,3/t1 ×4.
4. Shim washers ID4,3 στις απαιτούμενες παλιές κλάσεις 0,2/0,4/0,5 mm,
   μετά από μέτρηση του πραγματικού stack.
5. Inline ασφάλεια 3 A και θήκη, 18 AWG για motor/power, 22–24 AWG για
   logic/sense, κλέμες. Ρεύμα μοτέρ **δεν περνά από breadboard**.
6. Μεταλλικά βαρίδια περίπου 3,5 kg σε μικρές μονάδες, through-bolts,
   ροδέλες και nyloc για το ομοίωμα. Κανένα φορτίο σε τυπωμένο σπείρωμα.
7. Force gauge 0–100 N ή ισοδύναμη ζυγαριά έλξης, για μέτρηση actuator και
   αντιστάθμισης.

### HOLD μέχρι μέτρηση/CAD

- Δύο collars Ø8 δεν αγοράζονται ακόμη: set screw πάνω στην κορυφή του
  Tr8 δεν είναι αποδεδειγμένη αξονική συγκράτηση. Πρώτα μετριέται το G15
  και επιλέγεται inner-ring spacer/washer, δεύτερο πλήρες Tr8 nut ή άλλο
  θετικό axial retainer.
- Thrust bearing/ροδέλες ώσης μόνο αφού μετρηθεί το πραγματικό KFL08 stack
  και η φορά των αξονικών φορτίων.
- Gas strut ή ελατήρια μόνο αφού κλειδώσουν eye-to-eye μήκη, stroke και
  bolt-on anchors. Δεν ανοίγεται νέα οπή στην αψίδα.

## 3. Από πού προέρχεται το ιστορικό όριο 8 N·m

Το `P2-93g-corrected-load-cases.md` ορίζει δύο χωριστές καταστάσεις:

- LC1: 8.000 N·mm μετατρέπονται σε δύναμη Tr8 `F=8000/h(θ)`, με μέγιστο
  80,72 N στην παλιά κινηματική.
- LC2: ο Tr8 έχει **μηδενικό** φορτίο και ολόκληρα τα 8 N·m μπαίνουν σε
  μία crown/arch πλευρά μέσω του stop.

Στο παλιότερο structural screen η stop root stress ήταν 8,77 MPa έναντι
ορίου 10 MPa, δηλαδή utilization 0,877. Στο P2-93h η προτεινόμενη τοπική
διαδρομή crown pin/lug ήταν οριακή και το OD9 crown seat έπεφτε σε margin
0,930 στο συντηρητικό axial/prying case. Άρα το 8 N·m ήταν **structural
screening bound των τυπωμένων stops/crown/arch**, όχι rating του drive.

Έλεγχος της υπόλοιπης αλυσίδας:

- FIT0186: επίσημα 12 V, 251 rpm, stall 18 kg·cm ≈1,77 N·m, stall 7 A,
  no-load 0,35 A, ratio 43,8:1, 205 g. Πηγή: DFRobot FIT0186 wiki,
  <https://wiki.dfrobot.com/fit0186/>.
- Με Tr8 lead 2 mm, `F = 2πηT/lead`. Στο 1/3 stall και η=0,3 η ιδανική
  τιμή είναι περίπου 554 N· η εκτίμηση 470 N του χρήστη είναι εύλογη μετά
  από πρόσθετες απώλειες. Ακόμη και 470 N επί τον ελάχιστο ιστορικό
  μοχλοβραχίονα 99 mm αντιστοιχεί περίπου σε 46,5 N·m, πολύ πάνω από το
  structural bound.
- Για τη νέα P2-40 απαιτούνται μόνο 83,4 N ονομαστικά στην πιο δυσμενή
  θέση και 125,2 N στο 1,5× case πριν από αντιστάθμιση. Ο κοχλίας/μοτέρ δεν
  είναι το πρώτο όριο.
- Η πραγματική axial ικανότητα του KFL08, η συγκράτηση του Tr8 και το
  tooth/belt retention δεν έχουν ακόμη physical rating. Πρέπει να
  αποδειχθούν, αλλά κανένα υπάρχον στοιχείο δεν δείχνει ότι αυτά γέννησαν
  το όριο 8 N·m.

**Συμπέρασμα:** η αντιστάθμιση στοχεύει την πραγματική αδυναμία μειώνοντας
τη βαρυτική ροπή που περνά από actuator mounts και τυπωμένη αψίδα. Δεν
προστατεύει όμως από powered drive into stop ή impact. Τα νέα stops πρέπει
να υπολογιστούν χωριστά για **12,41 N·m**, να περάσουν το φορτίο στην
αψίδα και να προηγείται direction-specific hardware cutoff.

## 4. Κινηματική και επιλογές αντιστάθμισης

Για το planning χρησιμοποιούνται pivot `[387, 51,8]` mm, μάζα 4,208 kg,
CoM `[212,2, 157,35]` mm στο XZ και το ιστορικό line of action
`B=[260,-205,220]` προς `N(θ)=P+R(θ)[30,-205,110]`. Αυτά είναι paper
datums μέχρι να ενσωματωθεί το τελικό pivot της P2-40.

| γωνία | gravity torque N·m | actuator arm mm | axial force χωρίς αντιστάθμιση N |
|---:|---:|---:|---:|
| −3° | 6,978 | 113,952 | 61,2 |
| 0° | 7,216 | 113,571 | 63,5 |
| +15° | 8,097 | 105,144 | 77,0 |
| +20° | 8,270 | 99,108 | 83,4 |

Στο 1,5× το μέγιστο είναι 125,2 N. Με lead 2 mm και απαισιόδοξη η=0,2
αυτό ζητά περίπου 0,199 N·m στο μοτέρ, μόλις 11% του stall. Με απλή
γραμμική εκτίμηση μεταξύ 0,35 A no-load και 7 A stall, αναμένονται περίπου
0,85 A nominal και 1,10 A στο 1,5×. Είναι sizing estimates, όχι υποκατάστατο
της μέτρησης startup/friction/current.

Η no-load γραμμική ταχύτητα είναι 8,37 mm/s και η γωνιακή περίπου
4,2–4,8°/s. Το πλήρες sweep 23° είναι περίπου 5–6 s στα 12 V· στο bench
θα χρησιμοποιηθεί PWM περίπου 25%, στόχος ~1°/s.

### A. Ελατήριο έλξης

Paper model: mirrored στην +Y πλευρά της actuator line, συνολική δύναμη
45 N στο +20°, `k≈0,10 N/mm`. Η διαδρομή μήκους είναι 129,6–173,4 mm.
Απαιτεί bolt-on saddle σε υπάρχον crown/knee land και moving anchor πάνω
στο νέο πλαίσιο, όχι νέα οπή.

| γωνία | δύναμη ελατηρίου N | residual torque N·m | actuator force N |
|---:|---:|---:|---:|
| −3° | 49,38 | 1,351 | 11,9 |
| 0° | 48,78 | 1,676 | 14,8 |
| +15° | 45,89 | 3,272 | 31,1 |
| +20° | 45,00 | 3,810 | 38,4 |

Στο 1,5× design case η αντιστάθμιση δεν πολλαπλασιάζεται: το μέγιστο
actuator force είναι ~80,2 N. Current screen ~0,42–0,58 A nominal και
~0,83 A στο 1,5×. Σε απώλεια ισχύος ο residual gravity torque παραμένει
προς −3°. Ο Tr8×2 πιθανότατα είναι self-locking (lead angle ~4,55°), αλλά
αυτό πρέπει να δοκιμαστεί· αν backdrive/retention αποτύχει, το σύστημα
καταλήγει στο κάτω stop. Απαιτείται safety tether.

### B. Gas strut

Paper model: στην ίδια mirrored +Y line, 45 N στην έκταση και περίπου
0,10 N/mm αύξηση με συμπίεση.

| γωνία | δύναμη strut N | residual torque N·m | actuator force N |
|---:|---:|---:|---:|
| −3° | 45,00 | 1,850 | 16,2 |
| 0° | 45,60 | 2,037 | 17,9 |
| +15° | 48,49 | 2,999 | 28,5 |
| +20° | 49,38 | 3,377 | 34,1 |

Στο 1,5× design case η δύναμη του strut μένει ίδια: το μέγιστο actuator
force είναι ~75,8 N. Current screen ~0,45–0,55 A nominal και ~0,80 A στο
1,5×. Έχει καλύτερη αντιστοίχιση με την αύξηση της gravity
torque και προσθέτει damping. Απαιτεί όμως compact unit με closed
eye-to-eye ≤129,6 mm, extended ≥173,4 mm και stroke ≥43,8 mm ή διαφορετικά
anchors. Seal friction, ανοχή δύναμης και θερμοκρασία μετρώνται. Σε
απώλεια ισχύος συμπεριφέρεται όπως η A, με πιθανώς πιο αργή κάθοδο.

### C. Αντίβαρο

Περίπου 2,1 kg σε vector `[+175,-106]` mm από τον pivot ακυρώνει περίπου
το 50% της gravity torque. Residual 3,49/3,61/4,05/4,14 N·m και actuator
30,6/31,8/38,5/41,7 N. Δεν προτείνεται: προσθέτει 2,1 kg, αδράνεια και
impact energy, φορτίζει περισσότερο bearings/αψίδα και σε απώλεια ισχύος
μπορεί να drift προς οποιαδήποτε φορά κοντά στην ισορροπία.

### D. Μείωση μάζας πλαισίου

Μείωση 1,3→0,9 kg στο ίδιο περίπου CoM αφαιρεί μόνο
0,54/0,56/0,64/0,66 N·m. Residual 6,44/6,66/7,46/7,62 N·m και actuator
56,5/58,6/70,9/76,8 N. Είναι επιθυμητή optimization, αλλά δεν λύνει μόνη
της το stop/arch margin.

### Πρόταση

**45–50 N compact gas strut**, στη mirrored +Y πλευρά, με bolt-on saddle
σε ήδη υπάρχουσα διεπαφή και moving anchor στη νέα P2-40. Μειώνει το
κανονικό μέγιστο residual torque σε ~3,38 N·m και το 1,5× actuator force
σε ~75,8 N, στοχεύοντας την τυπωμένη load path. Δεν αγοράζεται πριν από το
CAD και physical length/force check. Αν δεν υπάρχει compact strut που να
χωρά, fallback είναι δύο συμμετρικά/ισοδύναμα extension springs συνολικής
δύναμης ~45 N. Τα hard stops εξακολουθούν να σχεδιάζονται για 12,41 N·m.

## 5. Ομοίωμα P2-40

Bench-only τυπωμένο πλαίσιο με:

- συνολική μάζα στόχο **4,208±0,050 kg**,
- CoM ως προς pivot `[-174,8,+105,5] mm` στο XZ, ανοχή ±5 mm,
- δύο κάθετες ράγες/slots X και Z για μεταλλικά βαρίδια,
- συμμετρία Y=0 και θετική συγκράτηση με through-bolts, ροδέλες και nyloc,
- ίδια pivot/trunnion interface με τη μελλοντική P2-40,
- tether με ικανότητα τουλάχιστον 5× το βάρος.

Πρώτα ζυγίζεται το κενό fixture, έπειτα λύνεται η θέση των επιμέρους
βαριδιών. Το CoM επαληθεύεται με reactions σε δύο στηρίξεις ή με ανάρτηση
σε δύο προσανατολισμούς. Η σημερινή σκηνή δεν έχει released fixed-pivot
cassette: το powered mock test δεν ξεκινά πριν σχεδιαστεί bench cassette
που βιδώνει μόνο σε υπάρχουσες interfaces.

## 6. Όρια και ανεξάρτητη ασφάλεια

- Hard stops ακριβώς −3° και +20°, με contact patch/striker που μεταφέρει
  το φορτίο στην αψίδα, ποτέ στον microswitch.
- NC microswitches περίπου −2° και +19°: ~1° πριν από τα stops.
- Κάθε limit κόβει **μόνο** το enable της επικίνδυνης φοράς και αφήνει την
  αντίθετη φορά για escape. Οι δύο paths οδηγούν χωριστά `R_EN/L_EN` του
  BTS #3, με driver-side pull-downs. Το D40 δεν παρακάμπτει τα switches.
- Τα R122/R123 της P2-100 Rev1 είναι DNP και δεν θεωρούνται έτοιμη safety
  chain. Το bench wiring πρέπει να την υλοποιήσει εξωτερικά και να
  επιβεβαιώσει polarity πριν συνδεθεί μοτέρ.
- Inline 3 A fuse, E-stop/power cut στο B+ και mechanical tether.
- Static screen του stop στα 12,41 N·m και ξεχωριστό χαμηλής ταχύτητας
  proof/impact test. Το firmware timeout είναι δεύτερη γραμμή, όχι safety.

## 7. Firmware — σχέδιο μόνο

Καμία αλλαγή ή φόρτωση σε Mega σε αυτό το βήμα. Η μελλοντική επέκταση του
`arduino/motion/drive_test_mega/drive_test_mega.ino` διατηρεί αμετάβλητα
E-stop D33, START D32, LED D34, drive pins και τα υπάρχοντα states.

- Εντολές: `TILT HOME`, `TILT GOTO -3|0|15|20`, `TILT JOG +/-`,
  `TILT STOP`, `TILT STATUS`, και bounded `CFG TILT_PWM/CURRENT`.
- AS5600 στο I²C 0x36 μαζί με MPU6050 0x68 στα D20/D21, 100 kHz. Έλεγχος
  magnet status/AGC, unwrap, sign και offset με φυσικό 0° jig· όχι OTP.
- Homing αργά προς το κάτω sense limit, stop, back-off, και ορισμός γωνίας
  από calibrated AS5600. Δεν γίνεται homing πάνω στο hard stop.
- Sensor-stale fault ~100 ms, host heartbeat 300 ms, bounded move timeout
  αρχικά 10 s και stuck-angle/current fault μετά από bench calibration.
- Το D34 παραμένει ένδειξη του υπάρχοντος state, δεν ιδιοποιείται από το
  tilt. Tilt status μπαίνει στη serial telemetry/console με versioned
  extension ώστε να μην σπάσουν οι τωρινοί consumers.
- Για το bench, `R_IS/L_IS` μπορούν προσωρινά να πάνε απευθείας σε A12/A13
  με κατάλληλο filter/protection και βαθμονόμηση έναντι του PSU. Η κλίμακα
  των clone BTS7960 δεν θεωρείται γνωστή. Για robot χρειάζεται χωριστό
  harness ή εγκεκριμένη PCB αλλαγή.

## 8. Bench test σε στάδια

| Στάδιο | Τροφοδοσία / CC limit | Ενέργεια και gate |
|---|---|---|
| α — AS5600 | motor PSU OFF· Mega USB 5 V, ή sensor rail 5 V/0,10 A | περιστροφή με το χέρι, 0x36 μαζί με 0x68, πρόσημο/unwrap/magnet status· PASS πριν από offset |
| β — microswitches | motor PSU OFF· Mega USB 5 V | continuity NC, sense input, direction-specific `R_EN/L_EN` cutoff και δυνατότητα escape· ποτέ force στον switch |
| γ — BTS #3 χωρίς μοτέρ | logic 5 V· B+ αρχικά 6 V/0,10 A, μετά 12 V/0,20 A | M+/M− αποσυνδεδεμένα, verify PWM polarity, zero command και hardware cutoff με meter/scope |
| δ — FIT0186 χωρίς φορτίο | 6 V/0,50 A για short jog· μετά 12 V/0,8–1,0 A | άκαμπτη βάση, φορά, no-load current, encoder/GT2, θερμοκρασία· startup CC αναμενόμενο |
| ε1 — ομοίωμα, μικρό εύρος | 6 V/1,0 A | κέντρο διαδρομής, ≤25% PWM, tether, παρατήρηση bind/backdrive |
| ε2 — ομοίωμα | 9 V/1,5 A | αργά μεταξύ sense limits, current/angle/time logging |
| ε3 — πλήρες εύρος | 12 V/2,0 A αρχικά· έως 12 V/3,0 A μόνο μετά PASS | στόχος ~1°/s, −3→0→15→20 και πίσω, cutoff/timeout/thermal test |

Το G20 δεν χρησιμοποιείται με το εργαστηριακό τροφοδοτικό. Ελέγχεται
αργότερα χωριστά πριν συνδεθεί στην Parkside. Το PSU CC δεν αντικαθιστά
ασφάλεια, E-stop ή hardware limits.

## 9. Μικρά βήματα μετά την έγκριση

1. Επιβεβαίωση με φωτογραφία/μέτρηση της έκδοσης των ήδη τυπωμένων feet,
   και αποτύπωση των διαθέσιμων bolt-on lands χωρίς λύσιμο/τρύπημα.
2. Standalone datum/interface source της νέας P2-40 + πραγματικής αψίδας,
   χωρίς archive/CONTEXT ONLY.
3. CAD μόνο του fixed-pivot bench cassette, stops/strikers και limit
   brackets· analytical screen 12,41 N·m.
4. CAD του adjustable mass/CoM dummy και dry fit χωρίς actuator.
5. Coupon των pivot/stop interfaces, μετά physical fit στην αψίδα.
6. CAD actuator stack με Tr8 300, KFL08/axial retention/GT2 και force
   measurement fixture.
7. Gas-strut envelope/anchor study και αγορά μόνο αν επιβεβαιωθούν μήκη,
   stroke και δύναμη. Διαφορετικά extension-spring fallback.
8. Εκτέλεση bench stages α→ε με μία έγκριση/ερώτηση ανά βήμα. Firmware
   upload μόνο μετά από ξεχωριστή ρητή έγκριση.

## Απόφαση που ζητείται

Έγκριση της κατεύθυνσης: νέα ανεξάρτητη βάση P2-108, stops σχεδιασμένα για
12,41 N·m, gas-strut target 45–50 N με extension-spring fallback, και
πρώτο επόμενο βήμα μόνο η επιβεβαίωση των πραγματικών arch interfaces και
το CAD των bench safety parts/ομοιώματος. Καμία αγορά gas strut, εκτύπωση
φέροντος μέρους ή firmware upload χωρίς νέα έγκριση.
