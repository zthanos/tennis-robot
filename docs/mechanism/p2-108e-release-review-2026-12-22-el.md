τι διαφέρει από το αναμενόμενο

# P2-108e — review αποδέσμευσης εκτυπώσεων (2026-12-22)

## Απόφαση

**HOLD — δεν αποδεσμεύεται κανένα STL του tilt bench για εκτύπωση.**

Η διεπαφή τροχού κλείδωσε από το φυσικό PASS του P2-106d σε socket Ø40,4,
4× στρογγυλές οπές Ø6,8 σε PCD62,4 (μετρημένο 62,4±0,3) και M6×22. Η ενεργή
P2-108e εισάγει αυτή την κοινή τελική γεωμετρία και δεν περιέχει PCD58 ή
ακτινικές σχισμές. Τα τυπωμένα P2-106b/c/d μένουν αμετάβλητα ως ιστορικά
μετρητικά artefacts.

Το CAD review περνά συγκρούσεις, συνδεσιμότητα, διαδρομή μπάλας και inventory,
όμως μόνο 8 από τα 18 bench STL περνούν όλα τα κοινά printability gates. Επιπλέον
δεν έχει γίνει proof-load συναρμολογημένου bench. Συνεπώς ένα επιμέρους PASS
δεν αποτελεί άδεια εκτύπωσης.

Machine-readable αποτέλεσμα:
[`p2108e-release-review.json`](../../cad/tilt-p2108/p2108e-release-review.json).

## Κλειδωμένη διεπαφή P2-40

| Datum | Τελική τιμή | Πηγή απόφασης |
| --- | ---: | --- |
| Hub socket | Ø40,4 mm | P2-106d physical PASS |
| Οπές ζάντας | 4× Ø6,8 mm, στρογγυλές | τελικό clearance |
| PCD | 62,4 mm | δύο ανεξάρτητες μετρήσεις, ±0,3 mm |
| Βίδες | M6×22 | υπάρχουσα ζάντα + flange 5 + ροδέλα 1,6 |

Η αυτόνομη πηγή είναι
[`p240-final-wheel-flange.scad`](../../cad/shared-flywheel-p240/p240-final-wheel-flange.scad)
και το STL περνά one-body, floating-island, tower, downward-face, slice,
bed και independent manifold gates. Αυτό κλειδώνει τη **γεωμετρία**· δεν
αποδεσμεύει περιστρεφόμενο τυπωμένο adapter χωρίς υλικό, ζυγοστάθμιση,
runout και guarded overspeed test.

## CAD και assembly gates

| Gate | Αποτέλεσμα | Τεκμήριο |
| --- | --- | --- |
| 1.617 pair-angle checks, −3°/0°/+20° | PASS | 0 unexpected collisions |
| Σάρωση μπάλας Ø66 | PASS | επαφή μόνο με τους δύο A1 |
| Συνδεσιμότητα / load paths | PASS | wheel→frame→hinge→cassette→arch συνεχές |
| HOLD inventory / bed envelope | PASS | 18/18 STL καταγεγραμμένα |
| Common printability, όλα τα μέρη | **FAIL** | 8 PASS, 10 FAIL |
| Assembled structural proof-load | **NOT RUN** | απαιτεί φυσικό bench |

## Printability ανά STL

| STL | Gate | Αιτία αν FAIL |
| --- | --- | --- |
| `p2108e_actuator_carrier` | FAIL | 47 slice sections, buffer width 1,004 < 1,600 mm |
| `p2108e_adapter_spider` | FAIL | 4 ασύνδετα σώματα, αναμένονται 1 |
| `p2108e_belt_guard` | FAIL | 5 ασύνδετα σώματα, αναμένονται 1 |
| `p2108e_cheek_L` | FAIL | downward face 191,09 mm² στο Z10 > 40 mm² |
| `p2108e_cheek_R` | FAIL | downward face 191,09 mm² στο Z10 > 40 mm² |
| `p2108e_d5065_dummy` | PASS | — |
| `p2108e_deck_lower_L` | FAIL | 37 slice sections, buffer width 0,083 < 1,600 mm |
| `p2108e_deck_lower_R` | FAIL | 37 slice sections, buffer width 0,083 < 1,600 mm |
| `p2108e_deck_upper_L` | FAIL | 37 slice sections, buffer width 0,083 < 1,600 mm |
| `p2108e_deck_upper_R` | FAIL | 37 slice sections, buffer width 0,083 < 1,600 mm |
| `p2108e_frame_standoff` | PASS | — |
| `p2108e_guide_L` | PASS | — |
| `p2108e_guide_R` | PASS | — |
| `p2108e_magnet_cap` | PASS | — |
| `p2108e_motor_ballast_cage` | PASS | — |
| `p2108e_nut_arm` | FAIL | floating slice islands |
| `p2108e_short_dclamp` | PASS | — |
| `p2108e_static_wheel_flange` | PASS | — |

## Blockers πριν από release

1. Τα 10 FAIL πρέπει να διορθωθούν ή να αποκτήσουν τεκμηριωμένη print pose
   και να ξαναπεράσουν τα ίδια κοινά gates, χωρίς whitelist.
2. Μετά από 18/18 PASS απαιτείται dry assembly με τα πραγματικά Tr8/G14,
   KFL08, FIT0186, A1 και M6×22, με επιβεβαίωση πραγματικής επαφής στις
   βιδωτές ενώσεις.
3. Απαιτείται στατικό proof-load της συναρμολογημένης διαδρομής φορτίου.
4. Η περιστρεφόμενη P2-40 απαιτεί ξεχωριστά τελικό υλικό, balance, runout και
   guarded overspeed· το bench review δεν αποδεσμεύει αυτόν τον κίνδυνο.

Μέχρι να κλείσουν όλα τα παραπάνω, το `stl-p2108e-hold/` παραμένει αυστηρά
review-only. Δεν αλλάζει κανένα ήδη τυπωμένο ✓ μέρος και δεν προστίθεται νέα
οπή στο ρομπότ.
