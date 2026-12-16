# Τι διαφέρει από το αναμενόμενο

1. Τα `+10/+36/+62 mm` **δεν ήταν μέτρηση χρήστη**: προέρχονταν από την
   παλιά γραμμή 99 του `cad/rear-pod/print-stack/README.md`. Το ενεργό
   `cad/rear-pod/stackable-box-p297.scad` και η τομή του committed
   `print-stack/p297_logic_box.stl` έχουν κέντρα στα **`+10/+38/+66 mm`**.
   Μέχρι να μετρηθεί το τυπωμένο box, source-of-truth είναι το CAD/STL και η
   παρούσα πρόταση χρησιμοποιεί `+10/+38/+66`. Το README διορθώθηκε ώστε να
   μην αναπαράγει ξανά τα παλιά datums. Η φυσική επαλήθευση παραμένει gate,
   επειδή το ήδη τυπωμένο αντικείμενο μπορεί να προέρχεται από παλιότερο STL.
2. Τα `60 + 56 = 116 mm` Mega/Pi χωρούν αριθμητικά στο εσωτερικό πλάτος
   περίπου `128 mm`, αλλά μένουν μόνο **12 mm gross** για δύο πλευρικά
   clearances, ενδιάμεσο κενό, ανοχές και κεφαλές στερέωσης. Η διάταξη είναι
   εφικτή ως κατεύθυνση, όχι ακόμη fit-approved.
3. Το IDC 2×25 απαιτεί ribbon 50 αγωγών. Ένα τυπικό 3M 3365/50 είναι
   **63,5 mm πλατύ**, άρα δεν περνά επίπεδο από το υπάρχον rear channel
   `12×22 mm`/άνοιγμα `10×14 mm`. Χρειάζεται δική του πλατιά λωρίδα στο
   ανοικτό πίσω μέρος, χωρίς τσάκισμα.
4. Η P2-100 στο επάνω tray χωρά σε κάτοψη και εγκρίθηκε με **JST PA
   side-entry**, όχι top-entry. Το mated envelope είναι περίπου `7 mm`
   κατακόρυφα και `13,8 mm` οριζόντια, αλλά το nominal `+66 → +82 = 16 mm`
   παραμένει οριακό μαζί με carrier, standoffs και PCB. Τα ribs και το L-beam
   του panel_collar απαιτούν ακριβές keep-out στο μελλοντικό CAD.
5. Δεν υπάρχει τεκμηριωμένη μάζα ή πλήρες ύψος για το πραγματικό
   Pi 5 + ψύκτρα/θήκη/NVMe του χρήστη, ούτε για ακρυλική θήκη + μελλοντική
   Mega adapter. Αυτά παραμένουν **να μετρηθούν**, όχι υποθέσεις.

# P2-97e — πρόταση νέων logic trays, χωρίς CAD/STL

## 1. Εγκεκριμένη αρχιτεκτονική κατεύθυνση

Η κατεύθυνση εγκρίθηκε, αλλά παραμένει **υπό physical-fit gates** πριν από
οποιοδήποτε CAD/STL:

- νέο κάτω `p297e_mega_pi_carrier`: ένα rear-removable tray στη CAD ράγα
  `+10`, με Mega + adapter και Pi 5 δίπλα-δίπλα·
- η μεσαία CAD ράγα `+38` μένει κενή και δεν τοποθετείται carrier·
- νέο επάνω `p297e_p2100_carrier`: tray στη CAD ράγα `+66`, για την P2-100
  `80×120 mm`, οπές `75×115 mm`, με JST PA side-entry προς service edge·
- το τυπωμένο `p297_logic_box`, οι ράγες και το `p299_panel_collar` δεν
  αλλάζουν. Τα παλιά `p297_mega_carrier`, `p297_pi5_carrier` και
  `p297_perf_carrier` μένουν ως ιστορικά fit-check parts και δεν
  αντικαθίστανται σιωπηρά.

Οι εικόνες της πρότασης είναι:

- [`p2-97e-logic-trays-section.svg`](../images/p2-97e-logic-trays-section.svg) —
  τομή ύψους, envelopes και διαφορά CAD/παλιού README·
- [`p2-97e-logic-trays-plan.svg`](../images/p2-97e-logic-trays-plan.svg) —
  κάτοψη κάτω tray και διαδρομές από το ανοικτό πίσω μέρος.

## 2. Ύψη και clearances

Οι τιμές `16/18/7 mm` είναι μετρήσεις χρήστη. **Το `~15 mm` ακυρώθηκε από τον χρήστη (2026-11-30): μετρήθηκε χωρίς τυπωμένους carriers**· ισχύει το CAD μέχρι φυσικό fit. Το `~13 mm` της adapter
είναι planning envelope της Φάσης 2b. Τα στοιχεία Pi/JST/ribbon προέρχονται
από τα αντίστοιχα drawings· όπου το πραγματικό accessory ή cable δεν είναι
γνωστό, η τιμή μένει gate.

| Στοιχείο | Envelope από carrier / PCB | Διαθέσιμο | Αποτέλεσμα |
|---|---:|---:|---|
| Mega + ακρυλική θήκη | 16 mm, 18 mm τοπικά στο USB-B | CAD: ~18 mm πάνω από τον carrier ως τη μεσαία ράγα (το ~15 mm του χρήστη ακυρώθηκε) | δεν χωρά αξιόπιστα σε ένα interval, όπως ήδη μετρήθηκε |
| Mega female headers | 7 mm | περιλαμβάνονται στη φυσική μέτρηση, αλλά ο ακριβής datum της κορυφής να σημειωθεί | input για το adapter stack |
| Mega + adapter + right-angle latching IDC | ~29–31 mm συνολικά | `+10 → +66 = 56 mm` έως το επάνω datum | **25–27 mm nominal υπόλοιπο**· PASS ως envelope, πριν από cable bend/fasteners |
| Pi 5 bare board | 85×56 mm, component heights στο official drawing | κάτω volume έως `+66` | κάτοψη PASS· πραγματικό συνολικό ύψος όχι ακόμη γνωστό |
| Official Pi 5 Active Cooler, μόνο ως reference | 63,5×42,5×13,7 mm | 56 mm από κάτω έως επάνω rail datum | height PASS για το official part· το accessory του χρήστη να μετρηθεί |
| P2-100 PCB | 80×120×1,6 mm planning, οπές 75×115 | επάνω carrier | κάτοψη συμβατή με τον παλιό 86,4×126,4 carrier envelope |
| JST PA `BxxB-PASK-1`, unmated header | 7,7 mm nominal | επάνω volume | δεν είναι το λειτουργικό worst case |
| JST PA standard housing + top-entry header, mated | 9,9 mm πάνω από PCB, πριν από wire bend | CAD `+66 → +82 = 16 mm` | **δεν επιλέγεται**: δεν υπάρχει αξιόπιστος χώρος για carrier/standoff/PCB και wire bend |
| JST PA side-entry, εγκεκριμένο | 7 mm vertical, 13,8 mm horizontal mated envelope | προς ανοικτό πίσω μέρος | επιλεγμένη κατεύθυνση· carrier 3,2 mm + standoff 4 mm + PCB 1,6 mm + connector 7 mm ≈ **15,8 mm**, άρα απαιτεί ακριβή datum/keep-out και ανοχή |
| 50-way ribbon, παράδειγμα 3M 3365/50 | 63,5 mm πλάτος, 0,89 mm nominal πάχος | rear channel 12×22 / opening 10×14 | **δεν περνά στο channel**· dedicated rear ribbon lane |
| Ακτίνα κάμψης ribbon | δεν δημοσιεύεται static minimum στο 3365 drawing | σχεδιαστική πρόβλεψη | κράτησε provisional **R≥10 mm** και καθόλου sharp fold· τελικό R από το επιλεγμένο cable datasheet/δοκιμή |

Το `~15 mm` usable gap είναι χωριστή παρατήρηση του χρήστη και **δεν ορίζει
τα κέντρα των rails**. Το committed CAD/STL δίνει ίσα pitches 28 mm, rails
στα `+10/+38/+66` και rail bodies περίπου `Z6,5…13,5`, `34,5…41,5` και
`62,5…69,5`. Αυτά είναι τα planning datums μέχρι να καταγραφούν με παχύμετρο
οι πραγματικές ράγες, η επιφάνεια έδρασης carrier και το local roof/keep-out.

Πηγές:

- [Raspberry Pi 5 product brief — 85×56, hole pattern και board profile](https://pip-assets.raspberrypi.com/categories/892-raspberry-pi-5/documents/RP-008348-DS-10-raspberry-pi-5-product-brief.pdf?disposition=inline)
- [Raspberry Pi Active Cooler mechanical drawing — 63,5×42,5×13,7](https://pip-assets.raspberrypi.com/categories/993-raspberry-pi-active-cooler/documents/RP-008187-DS-1-raspberry-pi-active-cooler-mechanical-drawing.pdf)
- [JST PA family drawing — 9,9 mm top-entry / 7 mm side-entry mated](https://www.jst.fr/core/file.get?path=doc%2Fjst%2Ffamily%2Fpdf%2Fepal0125.pdf)
- [3M 3365 ribbon drawing — 3365/50 width 63,5 mm](https://multimedia.3m.com/mws/media/22052O/3m-round-conductor-flat-cable-050in-3365-series-ts0080.pdf)

## 3. Κάτω tray: Mega + Pi 5

### 3.1 Κάτοψη

Το box έχει nominal εξωτερικό πλάτος 138 mm και τοίχωμα 5 mm, άρα περίπου
128 mm μεταξύ εσωτερικών faces. Η side-by-side τοποθέτηση καταναλώνει
`60+56=116 mm`. Για tray πλάτους 124…126 mm μένουν:

- 1…2 mm tray-to-wall clearance ανά πλευρά·
- περίπου 6…8 mm συνολικό board-to-board διάκενο, ανάλογα με τις πραγματικές
  προεξοχές και τις κεφαλές βιδών.

Αυτό είναι αρκετό μόνο αν:

1. το Pi τοποθετηθεί με τον blower/exhaust προς lattice window, όχι προς τη
   Mega/adapter·
2. κανένα USB/Ethernet overmould δεν εισβάλλει στο 116 mm packing width·
3. τα tie points και οι βίδες βρίσκονται έξω από τη λωρίδα αέρα·
4. γίνει 1:1 paper/foamboard fit με το πραγματικό Pi assembly και τη θήκη Mega.

Το tray δεν πρέπει να είναι απλή κλίμακα του παλιού carrier. Η μελλοντική
γεωμετρία χρειάζεται περιμετρικό rib, δύο διαμήκη ribs πάνω από/δίπλα στις
δύο rails, και local bosses για Mega/Pi. Δεν προστίθεται κεντρικό κατακόρυφο
τείχος που θα έπνιγε τη ροή αέρα.

### 3.2 Μάζες, βύθιση και κραδασμοί

| Φορτίο | Τεκμηριωμένη μάζα | Χρήση στον έλεγχο |
|---|---:|---|
| Arduino Mega 2560 Rev3 bare | 37 g, Arduino official store | μόνο η bare board· όχι η ακρυλική θήκη |
| ακρυλική θήκη + βίδες | άγνωστη | να ζυγιστεί |
| adapter PCB + IDC + headers | άγνωστη πριν από layout/BOM | να ζυγιστεί το assembled prototype |
| Raspberry Pi 5 bare | δεν δίνεται στο official product brief | να ζυγιστεί |
| ψύκτρα/θήκη/NVMe/βίδες χρήστη | δεν έχει ταυτοποιηθεί πλήρως | να μετρηθεί ύψος και μάζα ως ένα assembly |
| καλώδια που στηρίζονται στο tray | άγνωστη | να μην κρέμονται από connectors· strain relief στο tray/box |

Για screening μόνο, ένα επίπεδο PETG strip πλάτους 120 mm, πάχους 3,2 mm,
απλά εδραζόμενο σε απόσταση 116 mm, με `E=1,5 GPa`, δίνει περίπου
**0,041 mm στατικής βύθισης ανά 100 g** ομοιόμορφου φορτίου. Σε ισοδύναμο
5g γίνεται ~0,203 mm ανά 100 g. Αυτό δεν είναι release calculation: αγνοεί
anisotropy, creep, local bosses, rail/groove compliance και pull-out.

Gate για το μελλοντικό CAD:

- load case `5 ×` της πραγματικά ζυγισμένης πλήρους μάζας, μαζί με supported
  cable mass·
- predicted vertical deflection ≤0,5 mm και κανένα local contact με box/PCB·
- δύο positive rear retainers ή μία captive M3 service screw + ένα anti-rattle
  feature — όχι μόνο friction της αυλάκωσης·
- πραγματικό shake/tap test και 30 min θερμικό run πριν από drive test.

[Arduino Mega official mass source — 37 g](https://store.arduino.cc/products/arduino-mega-2560-rev3)

## 4. Ψύξη Pi 5

Το official Active Cooler δίνει maximum airflow 1,09 CFM και έως 8000 rpm,
αλλά αυτό δεν αποδεικνύει airflow για το accessory του χρήστη ή μέσα στο
box. Η προτεινόμενη ροή είναι:

`ανοικτό rear / lattice intake → Pi cooler → πλευρικό lattice exhaust`.

Κανόνες packaging:

- η Mega μπαίνει στην απέναντι πλευρά από την έξοδο του cooler·
- το 63,5 mm ribbon δεν περνά επάνω από intake, fan ή heatsink fins·
- USB/Ethernet/power δένονται στην περίμετρο, όχι σαν κουρτίνα μπροστά στο
  lattice·
- το Pi tray έχει ανοίγματα κάτω από την περιοχή cooler, αλλά όχι κάτω από
  mounting bosses·
- thermal gate με πραγματικό workload OAK/perception: log CPU temperature,
  fan rpm/throttle flags σε κλειστό panel και ακίνητο robot.

[Official Active Cooler specifications](https://www.raspberrypi.com/products/active-cooler/)

## 5. Διαδρομές και service

| Διαδρομή | Προτεινόμενη πορεία | Gate / αποφυγή |
|---|---|---|
| Pi USB-A ↔ Mega USB-B | κοντό καλώδιο επάνω στο κάτω tray, με δύο strain-relief points | μέτρηση overmould και ελάχιστης ακτίνας· να μη φορτίζει USB-B |
| Mega adapter ↔ P2-100 IDC | right-angle IDC προς ανοικτό πίσω μέρος, πλατιά κατακόρυφη λωρίδα ~66 mm και service U-loop | όχι μέσα στο 12×22 channel, όχι sharp fold, unlatch χωρίς να τραβιούνται headers |
| C1 USB adapter ↔ Pi | κρατά το υπάρχον +Y lattice tie near local Z55 και κατεβαίνει στην εξωτερική πλευρά του Pi | επιβεβαίωση 0,15 m lead/port orientation με τη νέα χαμηλή θέση Pi |
| OAK USB ↔ Pi | από επάνω/arch προς ξεχωριστή πλευρά του open rear και απευθείας σε USB3 | μακριά από fan intake και IDC ejectors |
| Ethernet | προς rear service edge με local tie πριν από RJ45 | χώρος για latch-finger και bend του overmould |
| Pi USB-C power | περιμετρικά, χωριστά από το flat ribbon, strain relief πριν από Pi | να μην περνά πάνω από cooler ή κάτω από αφαιρούμενο upper tray |
| P2-100 JST PA harnesses | side-entry προς rear/πλευρικά lattice openings | εγκεκριμένη φορά· ακριβές MPN/footprint και service loop στο μελλοντικό layout |

Service order:

1. αποσύνδεση/απασφάλιση του wide IDC με αντιστήριξη της adapter και της P2-100·
2. αφαίρεση του επάνω P2-100 tray από το open rear·
3. αποσύνδεση Pi power/Ethernet/OAK/C1 και του κοντού Pi↔Mega USB·
4. αφαίρεση του ενιαίου κάτω tray.

Το IDC και κανένα USB/JST harness δεν επιτρέπεται να λειτουργεί ως μηχανικό
retainer tray.

## 6. Keep-outs του επάνω tray

Η P2-100 χωρά στο παλιό perf-carrier outline, αλλά το νέο tray πρέπει να
δηλώσει τρεις διαφορετικές ζώνες:

1. **solid keep-out** του released panel L-beam στο `X=-69…-49` και όλων των
   ribs που κατεβαίνουν μέσα στο collar·
2. **mated-connector keep-out** περίπου 7 mm πάνω από PCB και 13,8 mm προς
   το service edge για το επιλεγμένο side-entry PA, συν το πραγματικό cable
   exit και strain relief·
3. **service-hand keep-out** στο open rear για latch release και probing.

Το current perf carrier έχει X extent ±43,2 mm, άρα η γυμνή πλάκα σταματά
5,8 mm πριν από την εσωτερική ακμή του L-beam στο X=-49. Αυτό δεν αρκεί για
connector, housing ή cable overhang. Το μελλοντικό CAD πρέπει να κάνει exact
intersection με `p299_panel_collar`, όχι bounding-box υπόθεση.

## 7. Μετρήσεις πριν από CAD

1. Κέντρα και πλάτος αυλάκωσης των τριών **φυσικών** rails από το logic-box
   floor· φωτογραφία με παχύμετρο και hash/όνομα του STL που τυπώθηκε. Μέχρι
   τότε ισχύουν τα CAD/STL `+10/+38/+66`, όχι τα παλιά README datums.
2. Pi assembly: μέγιστο `L×W×H`, μάζα, θέση/φορά fan intake-exhaust, όλα τα
   overmoulds συνδεδεμένα.
3. Mega + case + prototype adapter: πλήρης μάζα και carrier→highest-point.
4. Επιλεγμένο 50-way ribbon: ακριβές part number, πάχος και επιτρεπόμενη
   static bend radius.
5. P2-100: standoff height και ακριβές side-entry JST PA MPN/footprint· η
   επιλογή side-entry έχει εγκριθεί.
6. C1/OAK/USB-C/Ethernet καλώδια: connector body και bend envelopes.

## 8. Μελλοντικά CAD gates — όχι εκτελεσμένα τώρα

Μετά από τις παραπάνω μετρήσεις **και το bench + πρώτο drive test**:

- νέα ονόματα μόνο: `p297e_mega_pi_carrier` και
  `p297e_p2100_carrier`· τα παλιά carriers μένουν ιστορικά·
- `check-stl-printability.sh` και για τα δύο νέα STL·
- current scene gate: ακριβώς **48 υπάρχοντα collision pairs**, κανένα νέο·
- exact intersections με logic box, `p299_panel_collar`, panel ribs/L-beam,
  cables και connector service envelopes·
- physical fit coupon/cheap draft πριν από πλήρη εκτύπωση.

**ΣΤΑΜΑΤΑ εδώ:** δημιουργήθηκαν μόνο πρόταση και διαγράμματα. Δεν αλλάζει το
τυπωμένο logic box, δεν υπάρχει νέο SCAD/STL/G-code και δεν ξεκινά layout ή
παραγγελία PCB/connector. Περιμένουμε μετρήσεις rails, Pi assembly και μαζών,
καθώς και bench + πρώτο drive test.

## 9. Μετρήσεις χρήστη — Pi 5 assembly (2026-11-30)

Το Pi 5 είναι σε **μεταλλική θήκη** (αεραγωγοί πάνω διαγώνια και στο πλάι· Ethernet + USB στη μία στενή πλευρά).

| Μέγεθος | Τιμή |
|---|---:|
| Θήκη μήκος × πλάτος × ύψος | **90 × 70 × 42 mm** |
| USB Wi-Fi/receiver dongle, προεξοχή | 25 mm |
| Μάζα | εκκρεμεί |

Επιπτώσεις για το P2-97g:
- Το ύψος 42 mm (όχι ~25 του γυμνού Pi + official cooler) καθορίζει το κάτω επίπεδο: ≥ ~52 mm με 10 mm αέρα
  πάνω από τους αεραγωγούς.
- Side-by-side κατά το πλάτος του box (εσωτερικό ~180 mm): Mega θήκη 60 + Pi θήκη 70 = 130 mm, μακριές πλευρές
  κατά X (Mega 110, Pi 90 + dongle 25 → 115 mm μέσα στο ~128 εσωτερικό βάθος), θύρες προς το ανοιχτό −X.
- Η στερέωση γίνεται στη θήκη (φωλιά/σφιγκτήρες), όχι στις M2.5 του Pi.
- **Wi-Fi:** μεταλλική θήκη μέσα στο tower εξασθενεί το AP «TennisRobot»· πιθανή συμβολή στα SSH drops / RTT
  έως 1,8 s των Nav2 δοκιμών μέσω Wi-Fi. Πρόβλεψη θέσης για USB Wi-Fi με κεραία σε προέκταση, έξω/ψηλά.
