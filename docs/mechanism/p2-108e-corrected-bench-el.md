τι διαφέρει από το αναμενόμενο

# P2-108e — διορθωμένο bench, πλήρες ρομπότ και διαδρομή μπάλας

Το P2-108d δεν ήταν συναρμολογήσιμο όπως είχε παραδοθεί: ο ιμάντας είχε
ερμηνευτεί ως 160 δόντια αντί για 160 mm/80 δόντια, τα cheeks έκοβαν τους
τροχούς, οι βιδωτές ενώσεις είχαν κενά και το κάτω deck έκλεινε τη διαδρομή
της μπάλας. Η P2-108e αντικαθιστά αυτά τα datums με μετρημένη γεωμετρία και
παραμένει **HOLD — ΜΗΝ ΤΥΠΩΣΕΙΣ ΚΑΝΕΝΑ ΦΕΡΟΝ ΜΕΡΟΣ**.

## Διορθώσεις και μετρημένα datums

| Θέμα | P2-108d | P2-108e / αποτέλεσμα |
| --- | --- | --- |
| GT2-160 | 160 δόντια, C≈140 mm | 160 mm = 80T, 20T/20T, C=60 mm, slots 58…63 mm |
| Cheeks | Y±165…175, μέσα στο swept volume A1 | εσωτερική παρειά |Y|=234 mm, ακριβώς 5 mm από το radial swept volume |
| Decks/cheeks | κενό 8 mm | τα deck lands τελειώνουν στην εσωτερική παρειά των cheeks |
| Decks/standoffs | κενό 4 mm ανά πλευρά | κάτω top Z−27, πάνω underside Z+52, standoff 79 mm με πραγματική επαφή |
| Άρθρωση | κεντρική εγκάρσια γεωμετρία | δύο εξωτερικές κασέτες στα Y±249· ο διάδρομος μπάλας μένει ανοικτός |
| G14 | υπόθεση | Ø22 flange, Ø10,2 body, L15, 4×Ø3,5/PCD16, anti-backlash |
| KFL08 | υπόθεση | pitch 36, οπές Ø6, πάχος 12 mm |
| Microswitch | placeholder | 27,8×15,9×10,3, 2×Ø3,1/pitch22,2 διαγώνια |
| AS5600 | magnet Ø6 | PCB 23×23/4×Ø3 σε τετράγωνο16, **magnet Ø4×2**, nominal gap 1,5 mm (shim 0,5…2,5) |

Το FIT0186 χρησιμοποιεί το ίδιο μοντέλο που υπήρχε ήδη στο CAD του ρομπότ.
Δεν προστέθηκε οπή σε κανένα τυπωμένο/παγωμένο κομμάτι του ρομπότ.

## Διαδρομή μπάλας και V-οδηγά

Η σάρωση είναι συνεχές στερεό Ø66 από `[696,0,33]`, μέσω του κινούμενου
nip, πάνω από το ski από `[310,0,110]`, έως την έξοδο συλλογής
`[132,0,141]`. Ελέγχθηκε χωριστά στις −3°/0°/+20°.

| Μέγεθος | Τιμή |
| --- | ---: |
| Γυμνό πλάτος nip πριν από τα οδηγά | 58 mm |
| Καθαρό πλάτος εισόδου μετά | 345 mm |
| Αύξηση ονομαστικού capture width | 287 mm |
| Καθαρό throat | 71 mm |
| Μήκος οδηγού | 200 mm |
| Ημιγωνία V | 34,4° |
| Ελάχιστο κενό εμπρός άκρου από έδαφος στις −3° | 25,7 mm |
| Τομές της σάρωσης με πλαίσιο/ski/drive wheels/καλάθι/F | 0 mm³ |
| Επιτρεπτή επαφή | μόνο οι δύο A1 στο nip |

Η κάτοψη με την πράσινη σάρωση και τα κίτρινα οδηγά είναι
[`p2108e_ball_path_top.png`](p2-108e-full-robot-renders/p2108e_ball_path_top.png).

## Εσωτερικές συγκρούσεις και πλήρες ρομπότ

Το `p2108e-pair-check.py` εξήγαγε 34 ομάδες στερεών και έκανε 1.617
pair-angle checks. Τα context-context ζεύγη της βάσης 96/44 εξαιρέθηκαν·
ελέγχθηκαν όλα τα νέα ζεύγη P2-108e προς τη βάση.

| Πεδίο | −3° | 0° | +20° | Αποτέλεσμα |
| --- | ---: | ---: | ---: | --- |
| Απρόβλεπτες εσωτερικές τομές | 0 | 0 | 0 | PASS |
| Απρόβλεπτες νέες τομές έναντι 96/44 | 0 | 0 | 0 | PASS |
| Απρόβλεπτες τομές διαδρομής μπάλας | 0 | 0 | 0 | PASS |
| Προβλεπόμενες hardware engagements | 8 | 8 | 8 | PASS |

Οι προβλεπόμενες τομές είναι μόνο: Tr8↔KFL08, Tr8↔G14/nut arm,
belt↔δύο pulleys, AS5600 standoffs↔cassette, cassette↔υπάρχουσα αψίδα και
ball sweep↔A1. Το πλήρες machine-readable αποτέλεσμα βρίσκεται στο
[`p2108e-pair-results.json`](../../cad/tilt-p2108/p2108e-pair-results.json).

## Συνδεσιμότητα / συνεχής διαδρομή φορτίου

| Διαδρομή | Επαφές | Αποτέλεσμα |
| --- | --- | --- |
| A1 → flange → spider → D5065 dummy → upper deck | faces/υπάρχοντες άξονες M4/M6, gap 0 | PASS |
| upper/lower decks → 79 mm standoffs → outer cheeks | πραγματικά seats και through-M4 | PASS |
| outer cheeks → outboard hinge bolts → dual cassette → P2-93 | coaxial engagement και υπάρχοντες άξονες X258/Y±202/Z80,114 | PASS |
| Tr8/KFL08/carrier → arch | KFL face seat και fixed-end axes | PASS |
| G14 → nut arm → upper deck | trunnion engagement και 4×M4 face seat | PASS |

Το gate είναι PASS και για wheel→arch και για actuator→moving frame. Πλήρη
στοιχεία: [`p2108e-connectivity-results.json`](../../cad/tilt-p2108/p2108e-connectivity-results.json).

## Τελικό / bench / αλλάζει

| Στοιχείο | Τελικό | Bench P2-108e | Αλλάζει μετά τον έλεγχο |
| --- | --- | --- | --- |
| A1 και wheel interface | πραγματικοί A1, PCD κλειδώνει μετά το P2-106d | πραγματικοί A1, static only | τελικό PCD από μία μέτρηση μετά το fit |
| D5065 | πραγματικά μοτέρ, μεταλλικός/ζυγοσταθμισμένος adapter | τυπωμένα dummies και static adapters | υλικό, runout, balance, guarded overspeed |
| Πλαίσιο/cheeks/decks | φέρον μετά proof-load | πλήρης γεωμετρία HOLD | πάχος/υλικό μόνο μετά review/proof-load |
| Actuator | Tr8 200, G14, KFL08, FIT0186, 20T/20T | μετρημένα envelopes και C58…63 | fastening details μετά dry fit |
| AS5600 | Ø4×2, gap 0,5…2,5 | nominal 1,5 mm | shim μετά πραγματική ένδειξη |
| V-οδηγά | ανθεκτικό τελικό υλικό | geometry/collision HOLD | tuning μετά ball-feed test |

## Παραδοτέα και HOLD

- Πηγή bench: [`p2108e-real-wheel-bench.scad`](../../cad/tilt-p2108/p2108e-real-wheel-bench.scad).
- Πλήρης σκηνή: [`p2108e-full-robot-scene.scad`](../../cad/tilt-p2108/p2108e-full-robot-scene.scad).
- 18 review STL: `cad/tilt-p2108/stl-p2108e-hold/`, inventory/bed gate PASS.
- Εικόνες μηχανισμού: `docs/mechanism/p2-108e-renders/` (−3°/0°/+20° και exploded).
- Εικόνες πλήρους ρομπότ: `docs/mechanism/p2-108e-full-robot-renders/` (side/top/3-4/front σε όλες τις γωνίες).

**STOP / HOLD:** καμία εκτύπωση deck, cheek, guide, cassette, actuator part ή
άλλου φέροντος. Επιτρέπεται μόνο το χωριστό coupon P2-106d. Απαιτείται
έλεγχος χρήστη πριν από οποιαδήποτε μεταβολή αυτής της κατάστασης.
