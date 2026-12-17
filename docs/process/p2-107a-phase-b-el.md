τι διαφέρει από το αναμενόμενο

# P2-107a — Φάση Β και ανάλυση tower gate

Η Φάση Β ολοκληρώθηκε για τα οκτώ κρίσιμα artifacts χωρίς αλλαγή των
εκτυπώσιμων meshes. Η current scene παραμένει 98 σώματα και 44 collision
pairs. Το σημαντικό εύρημα είναι ότι το tower gate δεν αποτυγχάνει επειδή
αγνοεί την orientation: όλα τα συγκεκριμένα STL είναι ήδη αποθηκευμένα στην
πραγματική orientation εκτύπωσης και το script χρησιμοποιεί τον STL Z ως build
axis. Οι false positives προέρχονται από τον ορισμό του «tower» και από τη
χρήση του απόλυτου μικρότερου slice area.

## Push Φάσης Α

Τα commits έως και `ac7854de` έγιναν push στο
`origin/codex/shared-flywheel-intake-launcher` πριν αρχίσει η Φάση Β.

## Εξαγωγές ενεργών interfaces

- `shared-flywheel-intake-launcher-phase1.scad` → archive, με ενεργό closure
  στο `p240-moving-module-active.scad`.
- `shared-flywheel-transition-p252.scad` → archive, με ενεργό P2-53 closure
  στο `p253-transition-active.scad`. Τα rejected P2-57 και standalone
  historical selectors δεν μεταφέρθηκαν.
- `shared-flywheel-p267-tilted-arch.scad` → archive, με μόνο τα
  arch/sensor/ski/deflector/gate interfaces στο `p267-context-active.scad`.
- `shared-flywheel-p268-upright-wall.scad` → archive, με μόνο το feed closure
  στο `p268-feed-interface-active.scad`.
- `shared-rear-pod-p270.scad` → archive, με μόνο το legacy envelope που
  χρειάζεται body QA στο `p270-rear-pod-interface-active.scad`.
- `shared-flywheel-p271-basket-grid.scad` → archive, με τα προσωρινά
  current-scene basket/front modules στο `p271-basket-interface-active.scad`.
- `rear-pod-v2.scad` → archive, με ενεργό module/export closure στο
  `rear-pod-active.scad`. Εδώ διατηρήθηκε μεγάλο closure επειδή οι ενεργοί
  P2-86b/P2-90d exporters και QA χρησιμοποιούν σχεδόν όλους τους dispatchers.
- `oak_mount_x1.stl` → archive. Το ενεργό replacement παραμένει το
  `p299e_oak_bracket.stl`· δεν δημιουργήθηκε νέο mesh.

Commits ανά ομάδα: `be9d58dd`, `a27046f2`, `9f7c9f8c`, `a2356ffa`.
Ο πλήρης CSV ενημερώθηκε σε `phase=B-complete`. Τα 187 αβέβαια αρχεία δεν
μετακινήθηκαν.

## Μικρές διορθώσεις blockers

Στο commit `519c72da`:

- τα δύο `oak_s2_envelope` calls του `body-panels-f.scad` αντικαταστάθηκαν από
  το ενεργό `oak_lite_envelope` του P2-99e-b,
- το `p285-qa.sh` αναγνωρίζει πλέον το ακριβές μήνυμα
  `ERROR: Current top level object is empty.` ως αναμενόμενο empty result, ενώ
  parser errors και unknown modules παραμένουν fatal.

Το παλιό undefined OAK call στο `current-design-p293.scad` αφαιρέθηκε αντί να
προστεθεί δεύτερο physical body: το P2-99e-b bracket και το camera keep-out
υπάρχουν ήδη μέσα στο `p293g_arch_assembly`. Η άμεση προσθήκη του envelope ως
ξεχωριστού σώματος δοκιμάστηκε και άλλαζε το gate σε 99/44, άρα απορρίφθηκε.
Το no-geometry cleanup καταγράφηκε χωριστά στο commit `d85758bf`.

## Tower-gate diagnosis

- `foot_L/R`: chain Z99,2→109,8 mm, ύψος 10,6 mm, ελάχιστη περιοχή 10 mm²,
  ratio 3,29. Είναι το ήδη ταξινομημένο λοξό/engraved L/R edge και όχι
  ανεξάρτητος κατακόρυφος πύργος. Το απόλυτο minimum εμφανίζεται στο
  entry/exit tangent του glyph.
- `mast_cap_L/R`: δύο συμμετρικά σκέλη ξεκινούν από το bed, στενεύουν γύρω από
  το transverse opening και ενώνονται στο Z14. Ελάχιστη περιοχή 21 mm² και
  ratio 3,06: πραγματικό tower-like feature, αλλά μόλις 2% πάνω από το όριο
  και ήδη τυπωμένο επιτυχώς στην orientation του STL.
- `p299_panel_collar`: chain Z4,0→12,4 mm, ελάχιστη περιοχή μόνο 1 mm² και
  ratio 8,76. Πρόκειται για στιγμιαία τομή της 45° seam support/tangency πάνω
  στην face-down πλάκα, στην ίδια Z ζώνη 3→24 mm που είναι ήδη τεκμηριωμένη στο
  slice gate. Το `min(area)` μετατρέπει ένα tangent ενός layer σε δήθεν tower.
- `p299_c1_pedestal`: τρία posts ξεκινούν πάνω σε συνεχή πλάκα 4 mm και φτάνουν
  Z62. Οι περιοχές 292/160/160 mm² δίνουν 3,39/4,59/4,59. Είναι όντως ψηλά
  posts, αλλά είναι αγκυρωμένα σε πλατιά πλάκα· ο σημερινός αλγόριθμος πετά
  όλη την πληροφορία της βάσης μόλις το post αποχωριστεί από το main island.

Δεν προτείνεται blanket εξαίρεση όλων των επίπεδων πλακών, γιατί θα έκρυβε
πραγματικά ασταθή posts. Επίσης δεν χρειάζεται αλλαγή build axis για αυτά τα
αρχεία.

## Προτεινόμενη αλλαγή κανόνα — δεν εφαρμόστηκε

Προτείνεται συνδυασμός τριών αλλαγών, με regression fixture από τον αποτυχημένο
ramp-entry pusher v2 πριν ενεργοποιηθούν:

1. Για oblique/tangent chains, χρησιμοποίηση persistence-aware area (π.χ. 10ο
   percentile) και απαίτηση το ακραίο minimum να επιμένει τουλάχιστον τρία
   διαδοχικά layers πριν κυβερνήσει. Αυτό αντιμετωπίζει foot και panel collar
   χωρίς γενική εξαίρεση mesh.
2. Για chains που ξεκινούν πάνω από συνεχή base plate πάχους τουλάχιστον 3 mm,
   καταγραφή της attachment area και ξεχωριστό anchored limit 5,0. Το γενικό
   free-standing limit παραμένει κοντά στο 3.
3. Μικρή raster tolerance για bed-starting chains, προτεινόμενο strict limit
   3,2 αντί 3,0, ώστε το 3,06 των mast caps να μην εξαρτάται από cell 0,2 mm.

Acceptance πριν από commit κανόνα: τα έξι παραπάνω meshes πρέπει να περνούν,
το historical failed pusher να συνεχίζει να αποτυγχάνει και όλα τα άλλα
ενεργά print meshes να διατηρούν το αποτέλεσμα τους. Δεν άλλαξε τώρα ούτε το
`check-stl-towers.py`, ούτε allowance, ούτε STL.

## Verification Φάσης Β

- current scene: 98 σώματα ανά γωνία, 0 duplicates, 0 export failures και 44
  collision pairs,
- active dry-run exports: P2-93, chassis v3, P2-77 MPU, P2-85 ski και F rear
  PASS· rear-pod exports/checks PASS πριν από το γνωστό nonzero scene status,
- P2-93 QA PASS και P2-85 QA PASS· το `p285-qa.sh` πλέον ολοκληρώνεται PASS,
- pytest: 1044 passed / 19 skipped, console 22 passed,
- ROS contract στο Jazzy container: 8 passed,
- όλα τα Gazebo/URDF mesh paths επιλύονται,
- Gazebo simulation δεν εκτελέστηκε.

## P2-106a

Η θέση του Makerbase ODrive3.6 πάνω στην κινητή μονάδα παραμένει δεκτή υπό
όρο. Στο πρώτο νέο CAD P2-40 θα υπολογιστούν μάζα και ροπή tilt με 2×450 g
D5065, εκτιμώμενη μάζα controller, πραγματική/υπολογισμένη μάζα frame και
θέσεις των επιμέρους κέντρων μάζας. Δεν ξεκίνησε CAD P2-40 σε αυτή τη φάση.
