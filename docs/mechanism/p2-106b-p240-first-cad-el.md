τι διαφέρει από το αναμενόμενο

# P2-106b — πρώτο CAD της νέας P2-40: coupons και tilt screen

Η λέξη «hub 39» δεν είναι διάμετρος face: στο
`docs/hardware/ordered-parts.md` καταγράφεται ως **αξονικό πλάτος κέντρου με
τα ρουλεμάν 39 mm**. Γι’ αυτό το wheel coupon περιλαμβάνει ανοικτό U-gauge
39,0 mm, μαζί με το face template PCD58/bore10. Επίσης το PCD58 έχει μετρηθεί
από τις κεφαλές των τεσσάρων βιδών, αλλά το σπείρωμα/η πραγματική διάμετρός
τους παραμένουν άγνωστα: τα D4,6 είναι μόνο παράθυρα οπτικού/κεντρικού fit και
δεν γίνονται datum του τελικού adapter.

Το πρώτο screen με τις εγκεκριμένες 2×450 g για τα D5065 και provisional
μάζες controller/frame δεν επιβεβαιώνει το παλιό ιστορικό όριο 8 N·m. Δίνει
8,270 N·m στα +20°, 12,405 N·m με συντελεστή 1,5 και έως 8,976 N·m στη
δηλωμένη ευαισθησία. Συνεπώς το FIT0186+Tr8 παραμένει **μη αποδεσμευμένο**.

## Νέα ενεργή πηγή και όριο αυτού του βήματος

- `cad/shared-flywheel-p240/p240-datums-coupons.scad`: αυτοτελές source,
  χωρίς `use`/`include`, archive ή οποιοδήποτε από τα έξι `CONTEXT ONLY`
  interfaces.
- `cad/shared-flywheel-p240/export-p240-coupons.sh`: αναπαραγώγιμη εξαγωγή
  και κοινά printability gates.
- `cad/shared-flywheel-p240/p240-tilt-mass.py` και
  `p240-tilt-mass-results.json`: ρητό, αναπαραγώγιμο πρώτο-order mass/torque
  screen.

Δεν υπάρχει σε αυτή την παράδοση πλήρες P2-40 frame, motor station, adapter,
controller mount, swept volume ή installed STL. Τα paper interfaces
`collection_exit=[132,0,141]` και `feed_throat=[225,0,140]` καταγράφονται
μόνο ως στόχοι της επόμενης σχεδίασης. Δεν δημιουργείται νέα οπή στο P2-78
και δεν αλλάζει κανένα φυσικά τυπωμένο κομμάτι.

## Coupon τροχού A1

Το `cad/shared-flywheel-p240/print-coupons/wheel_interface_coupon.stl` είναι
ένα σώμα και συνδυάζει:

- θετικό pilot D9,8×5 για τη μετρημένη οπή D10, με σκόπιμη FDM ανοχή·
- τέσσερα παράθυρα D4,6 σε PCD58·
- ανοικτό U-gauge nominal 39,0 mm για το αξονικό πλάτος του hub.

Το footprint είναι 114×72 mm και το ύψος 8 mm. Ο solid όγκος είναι
14,888 cm³ (18,9 g αν τυπωνόταν συμπαγές PETG 1,27 g/cm³). Πριν εξαχθεί
οποιοδήποτε adapter, μετριούνται με παχύμετρο το τυπωμένο pilot, το PCD και το
άνοιγμα του U-gauge και μετά δοκιμάζεται στον πραγματικό τροχό. Το coupon δεν
είναι περιστρεφόμενο ή φέρον μέρος και δεν ελέγχει ζυγοστάθμιση.

## Coupon D5065 χωρίς μοτέρ

Το `cad/shared-flywheel-p240/print-coupons/d5065_face_shaft_coupon.stl` είναι
γεωμετρικό stand-in των εγκεκριμένων επίσημων datums: face D50,
PCD30/4×D4, κύριος άξονας D8 με προβολή 30 mm και flat βάθους 0,5 mm στα
τελευταία 24 mm. Η πλάκα πάχους 4 mm μπαίνει στο bed και ο dummy άξονας
τυπώνεται κατακόρυφα.

Το footprint είναι 50×50 mm και το ύψος 34 mm. Ο solid όγκος είναι
9,123 cm³ (11,6 g συμπαγές PETG). Είναι gauge για το μελλοντικό adapter CAD,
όχι απόδειξη ανοχής, σπειρώματος, αξονικής συγκράτησης ή αντοχής πραγματικού
D5065.

## Print gates

Και τα δύο STL είναι manifold/ένα σώμα και πέρασαν:

- floating islands: 0·
- separate towers: 0·
- downward-face violations: 0, μέγιστη μη υποστηριζόμενη επιφάνεια
  0,00 mm²·
- slice buffer width: τουλάχιστον 1,600 mm·
- wheel: 37 sections, μικρότερο island 75,31 mm²·
- D5065: 167 sections, μικρότερο island 48,89 mm².

Ρυθμίσεις Bambu P2S: supports OFF, χωρίς auto-orient, brim 4–6 mm,
τουλάχιστον 4 τοιχώματα. Τα STL βρίσκονται ήδη στην προβλεπόμενη print pose.

Το πλήρες `cad/check-current-scene.sh` παραμένει ακριβώς στην εγκεκριμένη
baseline: 96 σώματα σε καθεμία από τις −10/−3/0/+15/+20°, 44 collision
pairs, 0 duplicates και 0 export failures. Τα coupons δεν έχουν installed
pose και δεν προστίθενται στη σκηνή. Ο checker επιστρέφει μη μηδενικό status
όταν υπάρχουν τα γνωστά 44 pairs· η αποδοχή εδώ είναι η ρητή ισότητα 96/44,
όχι ισχυρισμός μηδενικών συγκρούσεων.

## Μάζα και ροπή tilt — screening, όχι release

Η άρθρωση του ενεργού P2-93 χρησιμοποιείται ως `[X,Z]=[387,51,837]` και η
ενεργή σύμβαση περιστρέφει το κινούμενο σώμα κατά `-angle` γύρω από Y. Το
screen δηλώνει ρητά τις ακόλουθες provisional συγκεντρωμένες μάζες:

- δύο πραγματικοί τροχοί: 1,508 kg στο screening CoM X180/Z140·
- δύο D5065: 0,900 kg στο X180/Z220·
- Makerbase ODrive3.6: 0,300 kg εκτίμηση, κοντά στον pivot στο X350/Z100·
- νέο πλαίσιο P2-40: budget 1,300 kg στο X245/Z150·
- δύο μεταλλικοί adapters: budget 0,200 kg στο X180/Z140.

Σύνολο 4,208 kg και υπολογιστικό CoM στο 0°
`[X=212,201; Z=157,348] mm`. Οι
απόλυτες στατικές ροπές βαρύτητας είναι 6,978 N·m στα −3°, 7,216 N·m στα
0°, 8,097 N·m στα +15° και 8,270 N·m στα +20°. Με frame 0,9…1,7 kg και
controller 0,2…0,4 kg, το +20° εύρος γίνεται 7,565…8,976 N·m. Το screen
1,5× της nominal χειρότερης γωνίας είναι 12,405 N·m.

Μόνο οι μάζες των τροχών και το εγκεκριμένο budget 450 g/D5065 έχουν τη
δηλωμένη βάση. Οι θέσεις CoM, τα 300 g του controller, τα 1,3 kg του πλαισίου
και τα 200 g των adapters είναι screening assumptions. Η επάρκεια
FIT0186+Tr8, τα stops και το duty cycle δεν παγώνουν πριν από πραγματικό
frame CAD, μηχανικό advantage/τριβές και φυσικό test.

## Υποχρεωτική σειρά φυσικού ελέγχου και σημείο στάσης

1. Τυπώνεται το wheel coupon, μετριούνται οι πραγματικές printed διαστάσεις
   και δοκιμάζονται bore/PCD/hub-width στον πραγματικό τροχό.
2. Τυπώνεται το D5065 dummy coupon και χρησιμοποιείται μόνο ως γεωμετρικό
   stand-in κατά το πρώτο adapter sketch. Δεν υποκαθιστά το πραγματικό μοτέρ.
3. Καταγράφονται fit, τζόγος/παρεμβολή και οι μετρημένες αποκλίσεις.
4. Η εργασία σταματά εδώ. Wheel adapter, motor stations, πλήρες frame,
   controller mount και swept-volume CAD περιμένουν το αποτέλεσμα των
   coupons και νέα έγκριση.
