τι διαφέρει από το αναμενόμενο

# P2-107a — closeout Βημάτων 0–4

Η Φάση Β είχε ήδη ολοκληρωθεί και έγινε push έως το commit `d3385906`. Στην
έναρξη αυτού του closeout υπήρχαν δύο ολοκληρωμένα αλλά ακόμη μη-pushed commits
(`b9a48e1f`, `9df4f045`) και μισοτελειωμένη μόνο η εφαρμογή του νέου tower
rule. Η εφαρμογή ολοκληρώθηκε και ελέγχθηκε πριν γίνει commit· δεν έμεινε
σπασμένη ενδιάμεση κατάσταση. Τα τέσσερα προϋπάρχοντα untracked PNG στο
`hardware/pcb/p2-100/print-1to1/` δεν σχετίζονται με το task και δεν
τροποποιήθηκαν.

## CONTEXT ONLY

Τα έξι extracted interfaces έχουν πλέον στην κορυφή την κοινή προειδοποίηση
ότι είναι μόνο ιστορικό collision context και όχι datum για νέο P2-40, καλάθι
ή F. Η ίδια προειδοποίηση υπάρχει στο `cad/ACTIVE-PRINT-SET.md`.

Commit: `b9a48e1f`.

## Φυσική baseline από τις φωτογραφίες 2026-12-17

Στο `cad/ACTIVE-PRINT-SET.md` προστέθηκε ενιαίος πίνακας
«ΦΥΣΙΚΑ ΤΥΠΩΜΕΝΟ / ΣΥΝΑΡΜΟΛΟΓΗΜΕΝΟ». Παγώνουν ως υπάρχοντα: P2-78,
τροχοί/FIT0403, ski R75 και βάσεις, η συναρμολογημένη P2-93, rear-pod base,
logic box P2-97g, εξοπλισμένο panel collar P2-99b και βάση C1 P2-99f. Το
logic box και το panel καταγράφονται ως τυπωμένα αλλά όχι ακόμη βιδωμένα.

Η έκδοση των φυσικών ποδιών παραμένει ρητά «προς επιβεβαίωση από τον χρήστη».
Η πάνω δοκός `lidar_half_L/R` + `sensor_joint_sleeve` είναι η μόνη εγκεκριμένη
εξαίρεση αντικατάστασης. P2-99e-b, tilt parts και P2-77 σημειώνονται ως μη
τυπωμένα. Νέα P2-40, καλάθι και F δεν επιτρέπεται να αλλάξουν άλλο ✓ μέρος.

## Tower gate

Πριν αλλάξει ο κανόνας προστέθηκε byte-for-byte το πραγματικό αποτυχημένο
pusher v2a από το commit `d50675a2` (blob
`2b088bffafedb0795576576f5d73651e9d3dfe09`). Το fixture αποτυγχάνει ακόμη:
ratio 4,95 με free-standing limit 3,2.

Ο νέος γενικός κανόνας εφαρμόζει:

- persistence τουλάχιστον 3 διαδοχικών layers,
- anchored limit 5,0 μόνο μετά από συνεχή βάση πάχους τουλάχιστον 3 mm, με
  τοπικό root-spreading credit και όχι credit για ολόκληρη την πλάκα,
- free-standing limit 3,2.

Αποτελέσματα των έξι γνωστών false positives:

| Mesh | Νέο αποτέλεσμα | Worst ratio / limit |
| --- | --- | ---: |
| `foot_L.stl` | PASS | 2,29 / 5,0 |
| `foot_R.stl` | PASS | 2,33 / 5,0 |
| `mast_cap_L.stl` | PASS | 3,06 / 3,2 |
| `mast_cap_R.stl` | PASS | 3,06 / 3,2 |
| `p299_panel_collar.stl` | PASS | 4,31 / 5,0 |
| `p299_c1_pedestal.stl` | PASS | 4,11 / 5,0 |

Ελέγχθηκαν επίσης όλα τα υπόλοιπα ενεργά STL του `print-arch/`, τα P2-97g
print meshes και το P2-99e-b: όλα παραμένουν PASS. Ο έλεγχος είναι
επαναλήψιμος με `bash cad/check-tower-gate-regression.sh`.

Commits: fixture `9df4f045`, κανόνας `a9788f1b`.

Δεν άλλαξε geometry ή STL σε αυτά τα βήματα και δεν ξεκίνησε P2-106b.
