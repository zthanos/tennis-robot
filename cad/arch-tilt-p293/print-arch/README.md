# PRINT ARCH — P2-96b

Μόνο τα STL αυτού του φακέλου αποτελούν το ισχύον print set της αψίδας.
Τα `*_L.stl` και `*_R.stl` είναι χωριστά, ήδη κατοπτρισμένα και έτοιμα στο
bed. **Δεν γίνεται mirror, rotate ή drop-to-bed στον slicer.** Τα R παράγονται
ως ακριβή κατοπτρικά των L: print-axis Y για foot/crossbar_end/mast/mast_cap
και print-axis Z με αυτόματο drop-to-bed για knee/crown. Τα παλιά
`lidar_half_L/R` και `sensor_joint_sleeve_x1` έχουν αντικατασταθεί από το
ενιαίο P2-99g και βρίσκονται μόνο στο archive.

Το `verify-p296b-mirrors.py` απαιτεί ίδιο vertex multiset μετά το mirror και
ίδια bounding extents. Ο exporter περνά κάθε STL από το κοινό gate για ένα
connected body, downward faces και τομές ≥1,6 mm / islands ≥25 mm².

**P2-97b — υποχρεωτική επανεκτύπωση foot:** το παλιό `foot_L/R` είχε
πραγματικό ligament μόλις 0,411 mm ανάμεσα στις δύο X240 εσοχές ροδέλας της
βάσης. Δεν ήταν στις πλευρικές παρειές με τις οπές. Το ήδη τυπωμένο παλιό
foot δεν επιτρέπεται να χρησιμοποιηθεί στο physical proof-load· τύπωσε ξανά
και τα δύο αρχεία αυτού του φακέλου. Ο exporter ελέγχει επιπλέον την canonical
φέρουσα γεωμετρία πριν από τη support-free περιστροφή, ώστε οι λοξές ακμές της
print orientation να μην μπορούν να κρύψουν πραγματικό λεπτό τοίχωμα.

- `coupon_foot_seats`: ελέγχει X240/X230 washer seats/recesses και ένα Z80
  pin clevis. Ενιαίο U-shaped test carrier, όχι φέρον installed part.
- `coupon_knee_pins`: ελέγχει τα πραγματικά knee bores Z80/Z114.

Κάθε coupon είναι ένα σώμα και έχει planning print time κάτω από 1 h· η
τιμή πρέπει να επιβεβαιωθεί από τον πραγματικό slicer πριν την εκτύπωση.

## P2-99e — `p299e_oak_bracket.stl` (FIT-CHECK)

Αντικαθιστά το `oak_mount_x1.stl` (P2-93d, 50° στο X450 — **ΜΗΝ ΤΥΠΩΣΕΙΣ**).
Έτοιμο στο bed: πλάκα κάτω, τοιχώματα προς τα πάνω· κανένα rotate στον slicer.
Πηγή `p299e-oak-bracket.scad`, export `export-p299e-oak.sh`, μελέτη
`docs/hardware/p2-99e-b-oak-d-lite-ff-el.md`.

Για την παραληφθείσα OAK-D-Lite FF: VESA 75 με σχισμές ±2,5 mm, δύο
αποστάτες Ø12×3 mm, M4×14, ανοικτό διάκενο ψύξης και USB-C keep-out.

## P2-99g — ενιαία άνω δοκός (FIT-CHECK)

Πηγή `p299g-sensor-beam.scad`, export και gates με
`export-p299g-sensor-beam.sh`.

1. Τύπωσε **πρώτα μόνο** το `p299g_end_coupon.stl` και δοκίμασέ το στο
   πραγματικό mast cap: οβάλ spigot 17×13 μέσα στην υποδοχή 18×14, M4 στη
   θέση Y128, πλήρης είσοδος χωρίς βία και χωρίς αισθητό rattle.
2. Μόνο μετά από επιτυχημένο physical fit τύπωσε το `sensor_beam.stl`.

Και τα δύο STL είναι ήδη σε διαγώνια print pose. Bambu: **supports OFF,
χωρίς auto-orient, brim 6 mm, τουλάχιστον 4 τοιχώματα**. Η πλήρης δοκός έχει
footprint 212,132×212,132×20 mm· με brim 6 mm μένουν περίπου 15,9 mm ανά
πλευρά σε bed 256×256.
