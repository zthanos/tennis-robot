τι διαφέρει από το αναμενόμενο

# P2-106d — νέο coupon φλάντζας τροχού

Το P2-106c απέτυχε επειδή το socket Ø39,4 ήταν σφιχτό και οι M6 άγγιζαν την
εξωτερική άκρη των οπών PCD58. Το P2-106d είναι **μόνο fit coupon**:

| Datum | P2-106d |
| --- | --- |
| Hub socket | Ø40,4 × 12,8 mm |
| Flange | Ø82 × 5 mm |
| Βίδες | 4× ακτινικές σχισμές Ø6,6 |
| Εύρος PCD | 58…62 mm |
| Hardware | M6×22, αλλαγή μία-μία |
| Προσανατολισμός | στην πλευρά ζάντας απέναντι από τη βαλβίδα· το edge-flat δείχνει την valve-free πλευρά |

Το STL είναι ένα watertight σώμα, 1.956 τρίγωνα, 82×81,212×17,8 mm και
26.540,87 mm³. Πέρασε one-body, floating-islands, tower stability,
downward-face, slice geometry ≥1,6 mm, bed 250×250 και independent manifold
gate. Το JSON είναι
[`p240d-wheel-flange-gates.json`](../../cad/shared-flywheel-p240/print-coupon-p240d/p240d-wheel-flange-gates.json).

Πηγή: [`p240d-wheel-flange-coupon.scad`](../../cad/shared-flywheel-p240/p240d-wheel-flange-coupon.scad)

STL: [`p240d_wheel_flange_coupon.stl`](../../cad/shared-flywheel-p240/print-coupon-p240d/p240d_wheel_flange_coupon.stl)

Εικόνα: [`p240d_wheel_flange_coupon.png`](p2-106d-renders/p240d_wheel_flange_coupon.png)

## Διαδικασία fit

1. Τοποθέτησε τον adapter στην πλευρά της ζάντας απέναντι από τη βαλβίδα.
2. Αντικατάστησε μόνο μία M6×15 κάθε φορά με M6×22, κρατώντας ροδέλα 1,6 mm.
3. Κέντραρε το Ø40,4 χωρίς πίεση και φέρε τις τέσσερις βίδες στις σχισμές.
4. Μέτρησε μία φορά το πραγματικό PCD μετά το fit και κατέγραψέ το πριν από τελικό adapter.

**Μόνο αυτό το coupon επιτρέπεται να τυπωθεί.** Είναι gauge, δεν επιτρέπεται
να περιστραφεί με τον τροχό και δεν αποδεσμεύει τελικό adapter.
