τι διαφέρει από το αναμενόμενο

# P2-99g — CAD/STL ενιαίας άνω δοκού

Η έγκριση πρόσθεσε συμπαγείς ζώνες γύρω από τις βίδες. Αυτό αύξησε
τον τελικό γεωμετρικό όγκο της δοκού από την πρώτη εκτίμηση 83,8 cm³ σε
102,2 cm³, ή περίπου 130 g συμπαγές PETG. Το envelope 276×24×20 mm, οι θέσεις
στήριξης, το P2-99e-b και το footprint παρέμειναν αμετάβλητα.

Στη ζώνη των mast M4 υπάρχει μία αναγκαία γεωμετρική διάκριση: η
μακριά κοίλη διατομή σταματά 20 mm πριν από κάθε άξονα Y=±128, αλλά
παραμένει η χωριστή τυφλή υποδοχή 18×14 mm που επιβάλλει το παγωμένο mast
cap. Μετά τη συναρμολόγηση το υπάρχον spigot 17×13 mm γεμίζει την υποδοχή
και λειτουργεί ως compression insert. Η δοκιμή αυτού του συνδυασμού είναι ο
λόγος που το coupon προηγείται υποχρεωτικά της πλήρους δοκού.

## Ενεργή πηγή και διεπαφές

Η νέα μοναδική πηγή είναι:

`cad/arch-tilt-p293/p299g-sensor-beam.scad`

Δεν έχει `use`/`include` προς archive, CONTEXT ONLY ή άλλη ιστορική γεωμετρία.
Ορίζει αυτοτελώς:

- installed envelope X=378…402, Y=−138…138, Z=344…364 mm·
- υποδοχές mast-cap 18×14 mm και M4 στα Y=±128·
- OAK M4 κατά X στα `[390,±35,354]`·
- διαγώνια print pose 45° με Zmin=0·
- το 50 mm θετικό άκρο για το coupon.

Γύρω από κάθε OAK M4 υπάρχει πλήρως συμπαγές block 20 mm, στα
Y=−45…−25 και Y=25…45. Οι τρεις κεντρικές κοιλότητες κλείνουν προς κάθε
συμπαγή ζώνη σε 14 mm. Οι εσωτερικές οροφές και οι διαμήκεις μεταβάσεις
έχουν κλίση τουλάχιστον 45° στην print pose.

## STL και σειρά φυσικής δοκιμής

1. `cad/arch-tilt-p293/print-arch/p299g_end_coupon.stl`
   
   Τυπώνεται πρώτο και μόνο το coupon. Πρέπει να δέχεται πλήρως το πραγματικό
   spigot 17×13 mm, η M4 να περνά χωρίς βία και να μην υπάρχει αισθητό
   rattle. Αποτυχία σε οποιοδήποτε από αυτά παγώνει την πλήρη δοκό.

2. `cad/arch-tilt-p293/print-arch/sensor_beam.stl`
   
   Τυπώνεται μόνο μετά από επιτυχές physical fit του coupon. Το STL είναι ήδη στραμμένο
   45°. Δεν γίνεται auto-orient, rotate, mirror ή drop-to-bed στον slicer.

Γεωμετρικοί όγκοι και μάζες συμπαγούς PETG 1,27 g/cm³:

- coupon: 17,71 cm³, περίπου 22,5 g·
- sensor beam: 102,21 cm³, περίπου 129,8 g.

Οι πραγματικές slicer μάζες εξαρτώνται από τα walls/infill. Οι παραπάνω τιμές
είναι συντηρητικά ανώτατα όρια από το στερεό CAD.

## Print gates

Ο ενιαίος exporter είναι:

`cad/arch-tilt-p293/export-p299g-sensor-beam.sh`

Τελικά αποτελέσματα coupon:

- 1 connected body, 0 floating islands·
- 0 separate towers, worst ratio 0,00·
- downward-face maximum 0,00 mm²·
- 97 slice sections, πάχος ≥1,600 mm, μικρότερο island 630,15 mm²·
- footprint 52,326×52,326×20,000 mm, bed margin 101,837 mm/πλευρά.

Τελικά αποτελέσματα sensor beam:

- 1 connected body, 0 floating islands·
- 0 separate towers, worst ratio 0,00·
- downward-face maximum 0,00 mm²·
- 97 slice sections, πάχος ≥1,600 mm, μικρότερο island 1.067,35 mm²·
- footprint 212,132×212,132×20,000 mm, bed margin 21,934 mm/πλευρά.

Ο έλεγχος envelope είναι εξαρτησιο-ελεύθερος στο `check-p299g.py`. Το
`check-p299g-fit.sh` δίνει PASS τόσο για τα δύο υπάρχοντα mast caps όσο και για το
αμετάβλητο P2-99e-b. Οι συνεπίπεδες επαφές μηδενικού όγκου επιτρέπονται·
πραγματική στερεή τομή πάνω από 0,01 mm³ αποτυγχάνει.

## Σκηνή

Το `cad/check-current-scene.sh` έδωσε:

- ακριβώς 96 σώματα στις −10°, −3°, 0°, +15° και +20°·
- 0 duplicates, 0 contained bodies, 0 export failures·
- 44 collision pairs.

Άρα το delta από τη βάση 98/44 είναι ακριβώς **−2 σώματα, +0 ζεύγη**.

## Archive και ενεργό print set

Τα παλιά `lidar_half_L.stl`, `lidar_half_R.stl` και
`sensor_joint_sleeve_x1.stl` μετακινήθηκαν με `git mv` στο:

`cad/archive/arch-tilt-p293/p299g-replaced-upper-beam/`

Οι retained exporters δεν τα αναδημιουργούν. Ο `export-p293-stls.sh` πέρασε σε dry-run
με μόνο την ενεργή κεντρική τραβέρσα και τα δύο arch sleeves. Το
`verify-p296b-mirrors.py` πέρασε για όλα τα ενεργά L/R ζεύγη.

Το `cad/ACTIVE-PRINT-SET.md` σημειώνει την P2-99g ως FIT-CHECK, το coupon ως πρώτο
υποχρεωτικό print και τα τρία παλιά STL ως archived.

## Bambu P2S

- supports: **OFF**·
- auto-orient: **OFF**·
- brim: **6 mm**·
- walls: **τουλάχιστον 4**·
- ακροφύσιο/στρώση: 0,4/0,28 mm όπως η εγκεκριμένη βάση·
- μην εφαρμόσεις rotate/mirror/drop-to-bed σε κανένα από τα δύο STL.

Για την πλήρη δοκό το brim αυξάνει το footprint σε περίπου 224,1×224,1 mm,
αφήνοντας περίπου 15,9 mm σε κάθε πλευρά του bed 256×256.

Η P2-99g έχει παραδοθεί ως CAD/STL **FIT-CHECK**. Δεν γίνεται RELEASED πριν από το
φυσικό coupon test.

## Φυσικό αποτέλεσμα coupon (2026-12-18)

Ο χρήστης τύπωσε το `p299g_end_coupon.stl` και το δοκίμασε στο πραγματικό mast cap: **PASS**
(το spigot κουμπώνει, η M4 περνά, χωρίς τζόγο). Επόμενο: εκτύπωση του `sensor_beam.stl`.
Η παλιά δοκός (`lidar_half_L/R` + sleeve) έχει ήδη αφαιρεθεί από την αψίδα.

**2026-12-18 (αργότερα):** η ενιαία `sensor_beam` τυπώθηκε και τοποθετήθηκε στην αψίδα με τα υπάρχοντα
mast caps. Ο χρήστης αναφέρει ότι είναι **σταθερή** (η γωνία/τζόγος της παλιάς κεντρικής ένωσης εξαφανίστηκε).
Εκκρεμεί: τοποθέτηση P2-99e-b + OAK-D-Lite με M3×35 + ροδέλα στα ένθετα M3.
