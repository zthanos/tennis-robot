# P2-106b — νέα ενεργή P2-40, πρώτο CAD

Το `p240-datums-coupons.scad` είναι νέα αυτοτελής ενεργή πηγή χωρίς imports
από archive ή από τα έξι `CONTEXT ONLY` αρχεία. Σε αυτό το βήμα δεν αποδεσμεύει
πλαίσιο, motor station, adapter ή πλήρη moving assembly.

Εξαγωγή:

```bash
OPENSCAD_BIN=/snap/bin/openscad-nightly bash cad/shared-flywheel-p240/export-p240-coupons.sh
```

Τύπωσε πρώτα τα δύο coupons:

- `print-coupons/wheel_interface_coupon.stl`: D9,8 pilot για bore D10,
  4×D4,6 παράθυρα σε PCD58 και ιστορικό ανοικτό gauge 39 mm. Η φυσική
  δοκιμή 2026-12-18 απέδειξε ότι το 39 είναι **OD hub**, όχι αξονικό πλάτος.
- `print-coupons/d5065_face_shaft_coupon.stl`: πλάκα D50, PCD30/4×D4 και
  dummy shaft D8×30 με flat 0,5×24 mm. Δεν υποκαθιστά φυσικό D5065.

Και τα δύο είναι FIT-CHECK, όχι φέροντα ή περιστρεφόμενα μέρη.

## P2-106c

Το `p240c-wheel-adapter-fit.scad` και το
`export-p240c-adapter-coupons.sh` δίνουν δύο νέα, χωριστά fit coupons:

- wheel flange: socket Ø39,4×12,8, 4×Ø6,6 σε PCD58 και Ø13 washer seats,
- D5065 shaft clamp: D8,3 D-bore, 21,5 mm engagement, split και δύο M4
  pinch axes.

Είναι αυστηρά gauges. Δεν επιτρέπεται περιστροφή τους με τον τροχό.

## P2-106d — διορθωμένο wheel-flange coupon

Το `p240d-wheel-flange-coupon.scad` αντικαθιστά μόνο το αποτυχημένο coupon
φλάντζας: socket Ø40,4 και 4× ακτινικές Ø6,6 για PCD58…62. Το
`export-p240d-wheel-flange-coupon.sh` αναπαράγει το ένα STL στο
`print-coupon-p240d/`. Το coupon έχει ήδη τυπωθεί και περάσει: μένει
**παγωμένο ✓, χωρίς ανάγκη επανεκτύπωσης**, static fit μόνο και ποτέ περιστροφή.

**PHYSICAL PASS 2026-12-22:** δύο ανεξάρτητες μετρήσεις κλείδωσαν
PCD=62,4±0,3 mm. Το τυπωμένο coupon μένει παγωμένο ως μετρητικό artefact·
δεν είναι πλέον datum τελικής οπής. Η κοινή τελική γεωμετρία P2-40 είναι
`p240-final-wheel-flange.scad`: 4× στρογγυλές Ø6,8 σε PCD62,4, socket Ø40,4
και M6×22. Τα PCD58 των P2-106b/c είναι ιστορικά/superseded, όχι ενεργά.
