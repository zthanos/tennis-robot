τι διαφέρει από το αναμενόμενο

# P2-107a — Απογραφή και σταδιακό καθάρισμα του `cad/`

Η ενεργή σκηνή διατηρεί τη βάση των 98 σωμάτων και 44 ζευγών, αλλά δεν είναι
καθαρή ως προς την προέλευση της γεωμετρίας: οκτώ αρχεία που έχουν αντικατασταθεί
εξακολουθούν να καταναλώνονται από ενεργές ροές. Επιπλέον, τα 24.502 untracked
αρχεία κάτω από `cad/independent-check/out/` είναι generated cache και όχι
σχεδιαστικά αρχεία προς αρχειοθέτηση.

Η παρούσα αναφορά είναι το παραδοτέο του Βήματος 1 και η βάση επιλογής για τις
φάσεις του Βήματος 2. Η απογραφή έγινε στις 2026-12-17 χωρίς αλλαγή γεωμετρίας.

## Αποτέλεσμα απογραφής

- 530 versioned αρχεία στόχου: 140 SCAD, 311 STL, 29 shell scripts και 50 Python.
- 171 ενεργά, 358 superseded και 1 απορριφθέν.
- 281 high-confidence, 62 medium-confidence και 187 low-confidence κρίσεις.
- 349 προτεινόμενες μετακινήσεις με 617 εισερχόμενες αναφορές από διακριτά
  αρχεία ανά μετακίνηση στην αρχική στατική απογραφή.
- Ο πλήρης πίνακας βρίσκεται στο
  `docs/process/p2-107a-old-to-new-paths.csv`.
- Τα 187 αβέβαια αρχεία και το κριτήριο για το καθένα βρίσκονται στο
  `docs/process/p2-107a-uncertain-files.csv` και παραμένουν στη θέση τους.

## Πηγή και κανόνας κατάταξης

Η κατάταξη συνδυάζει το `cad/ACTIVE-PRINT-SET.md`, τη closure των imports του
`cad/check-current-scene.sh`, τα ενεργά export/QA scripts και εισερχόμενες
αναφορές από tracked αρχεία. Ένα αρχείο χαρακτηρίζεται high-confidence
superseded μόνο όταν υπάρχει ρητή ένδειξη replacement/archive/rejection ή όταν
βρίσκεται ήδη σε ιστορικό archive με σαφές phase provenance.

Το ότι ένα όνομα εμφανίζεται σε ιστορική παράγραφο ή σε σχολιασμένο τμήμα του
`ACTIVE-PRINT-SET.md` δεν το κάνει ενεργό. Αντίστροφα, ένα superseded generator
δεν γίνεται ενεργό επειδή η current scene εξακολουθεί να το εισάγει: αυτό είναι
αντίφαση που πρέπει να λυθεί στη Φάση Β.

## Κρίσιμες superseded εξαρτήσεις — Φάση Β

Τα παρακάτω δεν μετακινούνται στη Φάση Α:

1. `cad/arch-tilt-p293/print-arch/oak_mount_x1.stl`
2. `cad/modular-test-chassis/shared-flywheel-intake-launcher-phase1.scad`
3. `cad/modular-test-chassis/shared-flywheel-p267-tilted-arch.scad`
4. `cad/modular-test-chassis/shared-flywheel-p268-upright-wall.scad`
5. `cad/modular-test-chassis/shared-flywheel-p271-basket-grid.scad`
6. `cad/modular-test-chassis/shared-flywheel-transition-p252.scad`
7. `cad/modular-test-chassis/shared-rear-pod-p270.scad`
8. `cad/rear-pod/rear-pod-v2.scad`

Για καθένα θα εξαχθεί σε νέο ενεργό αρχείο μόνο το module/interface που
χρειάζεται η ενεργή σκηνή. Μετά θα αλλάξουν οι consumers και μόνο τότε θα
μετακινηθεί η ιστορική πηγή. Τα P2-52/P2-53/P2-67/P2-68/P2-70/P2-71 δεν
θεωρούνται datums του νέου P2-40 ή καλαθιού.

## Φάση Α — αυστηρό σύνολο

Η Φάση Α περιλαμβάνει μόνο αρχεία που ικανοποιούν όλα τα παρακάτω:

- `status=superseded` και `confidence=high` στην απογραφή,
- υπάρχει καθορισμένο νέο path κάτω από `cad/archive/<subsystem>/<phase>/`,
- δεν είναι ένα από τα οκτώ κρίσιμα,
- κανένα εισερχόμενο reference από αρχείο που η απογραφή χαρακτηρίζει ενεργό,
- κανένα εισερχόμενο reference από `.sh`, `.py`, `tests/` ή `gazebo/`.

Οι αναφορές μόνο από τεκμηρίωση, manifests, result JSON ή ήδη ιστορικά αρχεία
δεν αποκλείουν τη μετακίνηση· ενημερώνονται στο δεύτερο commit. Με αυτό το
κριτήριο η αρχική επιλογή της Φάσης Α περιλάμβανε 142 αρχεία. Το πρώτο pytest
αποκάλυψε 11 v2-chassis STL fixtures των οποίων τα paths κατασκευάζονται
δυναμικά από ενεργό test/measurement script και επομένως δεν είχαν εμφανιστεί
στον textual graph. Τα 11 επαναφέρθηκαν στην αρχική θέση και σημειώθηκαν
`later-review`. Η διορθωμένη Φάση Α περιλαμβάνει 131 αρχεία: 21 SCAD, 104 STL,
5 shell scripts και 1 Python αρχείο. Από αυτά τα 123 βρίσκονταν ήδη σε
διάσπαρτους subsystem `archive/` φακέλους και ενοποιήθηκαν κάτω από
`cad/archive/`.

## Φάση Γ — αβέβαια

Και τα 187 low-confidence αρχεία μένουν στη θέση τους. Το CSV καταγράφει για
κάθε ένα: path, τύπο, προτεινόμενη κατάσταση, υπάρχον evidence, εισερχόμενες
αναφορές, scene/workflow/manifest flags και τον λόγο που δεν επιτρέπεται
αυτόματη μετακίνηση. Η απόφαση θα γίνει ανά subsystem μετά τη Φάση Β.

## Προτεινόμενη τελική δομή

- `cad/<subsystem>/`: μόνο ενεργές πηγές, exporters, QA και current STL.
- `cad/archive/<subsystem>/<phase>/`: superseded ή rejected artifacts.
- Κάθε archive phase έχει `README.md` με replacement, λόγο αρχειοθέτησης,
  τελευταίο έγκυρο gate και ρητή απαγόρευση χρήσης ως νέο datum.
- Το `cad/independent-check/out/` παραμένει generated cache και δεν μεταφέρεται.

## Commit και verification gate της Φάσης Α

Η Φάση Α εκτελέστηκε στα εξής commits:

1. `9fd21d63`: μόνο `git mv`, χωρίς αλλαγή περιεχομένου,
2. `96a1133e`: ενημέρωση αναφορών και προσθήκη archive README,
3. `38f6b549`: διορθωτική επαναφορά των 11 fixtures που αποδείχθηκε ότι
   καταναλώνονται από ενεργά tests, μαζί με τη διόρθωση των CSV/README.

Δεν έγινε αλλαγή γεωμετρίας και δεν διαγράφηκε αρχείο. Το τελικό σύνολο της
Φάσης Α είναι 131 μετακινήσεις· τα 11 fixtures έχουν `phase=later-review` στον
πλήρη πίνακα και παραμένουν στα αρχικά subsystem paths.

## Αποτελέσματα verification μετά τη Φάση Α

- **Current scene:** ακριβώς 98 σώματα, 0 duplicates, 0 export failures και 44
  collision pairs στις γωνίες −10°/−3°/0°/+15°/+20°. Το
  `check-current-scene.sh` επιστρέφει status 1 επειδή το ίδιο το gate θεωρεί τα
  γνωστά 44 ζεύγη failure· οι μετρήσεις του baseline δεν άλλαξαν.
- **Export/QA:** πέρασαν τα ενεργά dry-run exports P2-93, rear-pod v2, chassis
  v3, P2-77 MPU, ski mounts και F rear panels. Το P2-93 QA, τα exact-solid
  checks, τα rear-pod printed-joint checks και το chassis-hole alignment
  πέρασαν. Το rear-pod wrapper σταματά στο παραπάνω status 1 της current scene,
  αφού πρώτα ολοκληρώσει επιτυχώς τα δικά του 21 exports και checks.
- **Pytest χωρίς ROS:** `1044 passed, 19 skipped` με το προδιαγεγραμμένο
  plugin isolation και `scipy`, εξαιρώντας μόνο τα δύο tests που εκτελέστηκαν
  χωριστά. Το console app έδωσε επιπλέον `22 passed`.
- **ROS contract:** απομονωμένο build του `tennis_robot_msgs` και εκτέλεση στο
  Jazzy container έδωσαν `8 passed` για
  `tests/test_perception_contract_ros.py`. Δεν εκτελέστηκε Gazebo simulation.
- **Gazebo/URDF paths:** όλα τα XML `package://tennis_robot/meshes/...` και
  `model://...` references σε SDF/world/URDF/xacro επιλύονται σε υπάρχοντα
  αρχεία.
- **Assemblability:** τα exact-solid, tool-approach, insertion, part-install,
  printed-joint και chassis-hole gates περνούν. Η αλυσίδα σταματά στο
  προϋπάρχον `p285-qa.sh`: η τρέχουσα OpenSCAD nightly γράφει το αναμενόμενο
  empty top-level ως `ERROR`, ενώ το script το ταξινομεί πριν από τον κλάδο
  `EMPTY`; επιπλέον το ενεργό `body-panels-f.scad` καλεί το παλιό
  `oak_s2_envelope`, το οποίο δεν ορίζεται στο ενεργό P2-99e-b αρχείο. Κανένα
  από τα inputs αυτών των failures δεν μετακινήθηκε ή τροποποιήθηκε στη Φάση Α.
- **Printability blockers:** το τρέχον tower gate αποτυγχάνει, χωρίς αλλαγή των
  αντίστοιχων meshes, στα `foot_L`/`foot_R` (3,29),
  `mast_cap_L`/`mast_cap_R` (3,06), `p299_c1_pedestal` (3,39/4,59/4,59) και
  `p299_panel_collar` (8,76), με όριο 3. Τα υπόλοιπα ελεγμένα ενεργά P2-93,
  P2-97g και P2-99 meshes πέρασαν.

Άρα το κριτήριο «ίδια αποτελέσματα» ικανοποιείται ως προς τη scene, τα exports,
τα tests και τα paths, αλλά το repository δεν έχει συνολικά πράσινο gate πριν ή
μετά τη Φάση Α: τα 44 scene pairs, το `p285-qa.sh` και τα παραπάνω tower ratios
είναι καταγεγραμμένοι baseline blockers. Η διόρθωσή τους θα ήταν αλλαγή πέρα
από το εγκεκριμένο move-only scope και δεν έγινε.

Η εγκεκριμένη Φάση Β, οι οκτώ εξαγωγές interface και η ανάλυση του tower gate
καταγράφονται στο `docs/process/p2-107a-phase-b-el.md`.
