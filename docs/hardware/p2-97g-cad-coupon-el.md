# τι διαφέρει από το αναμενόμενο

1. Το εγκεκριμένο envelope των 82 mm **χωρά** και τη μετρημένη perfboard,
   αλλά όχι στα provisional datums της πρότασης. Το lower-tray top έγινε
   `Z+7,2`, το upper-frame underside `Z+59,2` και το board underside
   `Z+68,4`. Έτσι το Pi κρατά ακριβώς 10,0 mm plenum, τα κάτω καλώδια των
   5 mm μένουν 1,0 mm πάνω από το frame μέσα στα ανοίγματα και η ξαπλωμένη
   perfboard τελειώνει στο `Z+79,4`, δηλαδή 2,6 mm κάτω από το interface
   `Z+82`.
2. Το ιστορικό open lattice αποτυγχάνει το νεότερο tower-stability gate.
   Το νέο box χρειάστηκε πέντε support-free περιμετρικούς δεσμούς ανά 15 mm
   ύψους. Δεν προστέθηκε waiver: το τελικό box περνά με worst ratio 2,34
   έναντι ορίου 3.
3. Το πρώτο full-scene run βρήκε νέο overlap 1,4 mm³ μεταξύ upper tray και
   rail στην πίσω γωνία. Το captive-M3 bridge μετακινήθηκε πίσω από την
   είσοδο της ράγας· το τελικό run επέστρεψε στα ίδια ακριβώς 48 ιστορικά
   ζεύγη (`added=[]`, `removed=[]`).
4. Η solid-PETG άνω εκτίμηση του νέου box είναι 367,9 g, πάνω από το
   planning εύρος 245…285 g της πρότασης, κυρίως λόγω των μόνιμων lattice
   ties και των δύο επιπέδων rails. Είναι συντηρητικό solid-volume bound,
   όχι αποτέλεσμα slicer.

# P2-97g — CAD, STL και coupon gate

Κατάσταση: **CAD/GATES ΟΛΟΚΛΗΡΩΜΕΝΑ — ΤΥΠΩΝΕΤΑΙ ΠΡΩΤΑ ΜΟΝΟ ΤΟ COUPON**.
Τα box/trays παραμένουν HOLD μέχρι να επιβεβαιώσει ο χρήστης τη φυσική
εφαρμογή του coupon. Δεν παράχθηκε G-code και δεν εγκρίνεται πλήρης εκτύπωση.

![P2-97g rear-service CAD](../images/p2-97g-cad-rear-service.png)

## 1. Παραγόμενα μέρη

| Μέρος | Λειτουργία | Κατάσταση |
|---|---|---|
| `p297g_logic_box.stl` | 82 mm replacement box, χωρίς κεντρικό channel, δύο επίπεδα rails | HOLD μετά τα CAD gates |
| `p297g_mega_pi_tray.stl` | κοινό lower tray Mega+adapter και Pi metal case | HOLD μέχρι coupon + πραγματικό mock-up |
| `p297g_perf_pcb_tray.stl` | κοινό upper tray perfboard / P2-100, pattern 75×115 | HOLD μέχρι coupon |
| `p297g_rail_corner_coupon.stl` | ακριβές rail profile + ακριβής γωνία lower tray, δύο σώματα σε ένα STL | **ΤΥΠΩΣΕ ΠΡΩΤΑ ΜΟΝΟ ΑΥΤΟ** |

Τα ιστορικά `p297_logic_box`, `p297_mega_carrier`, `p297_perf_carrier` και
`p297_pi5_carrier` παραμένουν στον κώδικα/αρχεία και δεν είναι το ενεργό
installed scene.

## 2. Released datums και clearances

| Datum / envelope | Local Z (mm) | Αποτέλεσμα |
|---|---:|---|
| lower tray bottom / top | 4,0 / 7,2 | 3,2 mm tray μέσα στο keyed rail |
| Pi metal case top | 49,2 | 42 mm από την κορυφή του lower tray |
| upper frame underside / top | 59,2 / 62,4 | **10,0 mm Pi plenum**, αμετάβλητο |
| upper-board underside | 68,4 | 6,0 mm integrated standoffs |
| χαμηλότερο σημείο καλωδίων perfboard | 63,4 | 1,0 mm πάνω από frame· τα καλώδια περνούν από τα relief openings |
| perfboard top | 70,4 | `t_board=2,0 mm` |
| ψηλότερο εξάρτημα perfboard | 79,4 | `h_top=9,0 mm`, 2,6 mm κάτω από Z82 |
| μελλοντικό P2-100 + PA envelope | περίπου 77,0 | PCB 1,6 mm + side-entry envelope 7 mm |

Το μεγάλο `−Y` wire-relief βρίσκεται πάνω από τη Mega και δέχεται την πιο
φορτωμένη κάτω ζώνη. Το μικρότερο `+Y` relief δεν μειώνει το 10 mm plenum
πάνω από το Pi. Το box παραμένει open στο `−X`, χωρίς κεντρικό post/channel.

Η συγκράτηση είναι θετική: δύο rear-facing captive M3 στο lower tray και
ένα διαφορετικής θέσης rear-facing captive M3 στο upper tray, σε
RX-M3x5.7 seats του box. Τα screws/clips και οι assembly clamps
οριστικοποιούνται μετά το coupon και τις πραγματικές μάζες· τα CAD axes και
οι receiver seats υπάρχουν ήδη.

## 3. Continuous insertion gate

Το gate δεν χρησιμοποιεί μόνο endpoints ή αραιό sampling. Για κάθε
conservative occupied box υπολογίζεται το ακριβές Minkowski sum με ολόκληρο
το ευθύγραμμο τμήμα εισαγωγής κατά X και αυτό τέμνεται με το fixed CAD.

| Service case | Fixed geometry | Moving envelope | Intersection |
|---|---|---|---:|
| lower tray | νέο box, upper tray αφαιρεμένο | tray + Mega/adapter 31 mm + Pi 90×70×42 + retainer tabs | **0,000000000 mm³** |
| upper tray | νέο box + lower tray/Mega/Pi installed | tray + perfboard 80×120×11 + retainer tab/bridge | **0,000000000 mm³** |

Script: `cad/rear-pod/check-p297g-insertion-sweep.py`. Ο exporter δημιουργεί
τα προσωρινά QA solids σε προσωρινό directory και δεν τα καταγράφει ως
printable assets.

## 4. Printability και full-scene gates

Και τα τέσσερα STL περνούν `check-stl-printability.sh`:

| STL | bodies | floating | tower worst | downward max | slice minimum |
|---|---:|---:|---:|---:|---:|
| logic box | 1 | 0 | 2,34 / 3 | 30,24 / 40 mm² | 1,600 mm, 25,00 mm² |
| Mega+Pi tray | 1 | 0 | 0,63 / 3 | 0 mm² | 1,600 mm, 33,00 mm² |
| perf/P2-100 tray | 1 | 0 | 0,81 / 3 | 0 mm² | 1,600 mm, 33,00 mm² |
| coupon | 2 αναμενόμενα | 0 | 1,01 / 3 | 0 mm² | 1,600 mm, 84,01 mm² |

Το full scene στις `−10/−3/0/+15/+20°` έχει 97 bodies ανά γωνία, 0
duplicates, 0 contained και 0 export failures. Αναφέρει 48 collisions επειδή
το raw εργαλείο παραμένει fail-closed για τα ιστορικά ζεύγη· η ονομαστική
σύγκριση με το pre-change report είναι **48→48, added=[], removed=[]**.
Δεν υπάρχει ζεύγος `p297g_* × p299_panel_collar`, άρα το L-beam/rib keep-out
του αμετάβλητου collar παραμένει καθαρό και το scan plane δεν αλλάζει.

## 5. Μάζες και χρόνοι — συντηρητικά

Εκκρεμούν πραγματικές ζυγίσεις. Για mechanical handling χρησιμοποιούνται
μέχρι τότε τα εξής planning loads, όχι ως proof-load acceptance:

| Assembly | Συντηρητική μάζα σχεδίασης |
|---|---:|
| Pi 5 μεταλλική θήκη + dongles/cables | 0,30 kg |
| Mega ακρυλική θήκη + adapter/ribbon/USB | 0,20 kg |
| perfboard ή P2-100 + supported harness | 0,25 kg |
| lower tray payload σύνολο | 0,50 kg |

Από τα watertight STL, με solid PETG 1,27 g/cm³ και planning 40 g/h + 0,10 h
handling ανά STL:

| STL | Solid volume | Solid-PETG upper mass | Planning time |
|---|---:|---:|---:|
| logic box | 289,70 cm³ | 367,9 g | 9,30 h |
| Mega+Pi tray | 35,49 cm³ | 45,1 g | 1,23 h |
| perf/P2-100 tray | 17,85 cm³ | 22,7 g | 0,67 h |
| coupon | 3,07 cm³ | 3,9 g | 0,20 h |

Η πραγματική slicer μάζα θα είναι χαμηλότερη για shell/infill, αλλά δεν
χρησιμοποιείται ως δεδομένο μέχρι να υπάρχει το τελικό profile.

## 6. Coupon — μοναδικό επόμενο βήμα

![P2-97g rail/corner coupon](../images/p2-97g-rail-corner-coupon.png)

1. Τύπωσε **μόνο** `p297g_rail_corner_coupon.stl` στην ίδια φορά και στο ίδιο
   υλικό/profile που θα χρησιμοποιηθεί αργότερα.
2. Απομάκρυνε τα δύο σώματα και σύρε τη γωνία στο rail χωρίς λιμάρισμα.
3. Acceptance: πλήρης είσοδος με το χέρι, καμία εμπλοκή, καμία ορατή
   πλευρική ταλάντωση και αφαίρεση χωρίς μοχλό.
4. Αν αποτύχει, μέτρησε πραγματικό rail/tray πάχος και διάκενο. Αλλάζει η
   παράμετρος clearance και επανατυπώνεται μόνο το coupon.

**STOP:** κανένα `p297g_logic_box` ή tray δεν τυπώνεται πριν από τη φυσική
επιβεβαίωση του coupon. Μετά το coupon απαιτούνται πραγματικές μάζες,
1:1 mock-up των plugs/cables, thermal test, bench test και πρώτο drive test.

## 7. Αναπαραγωγή

```bash
OPENSCAD_BIN=/snap/bin/openscad-nightly bash cad/rear-pod/export-p297g.sh
bash cad/check-current-scene.sh
```

Το δεύτερο command επιστρέφει non-zero λόγω των 48 ιστορικών raw pairs·
acceptance είναι η ακριβής σύγκριση της λίστας και όχι ένα τεχνητό exit 0.
