# P2-108b — no-purchase tilt bench

Η πηγή `p2108b-bench.scad` είναι αυτοτελής και χρησιμοποιεί μόνο τις
επιβεβαιωμένες bolt-on διεπαφές της τυπωμένης αψίδας. Το assembly είναι
κινηματικό/clearance preview. Μόνο τα τέσσερα `print-coupons/*.stl` είναι
αποδεσμευμένα, αποκλειστικά για fit/contact έλεγχο χωρίς φορτίο.

```bash
OPENSCAD_BIN=/snap/bin/openscad-nightly \
  bash cad/tilt-p2108/export-p2108b-coupons.sh
```

Τα JSON παράγονται από τα `p2108b-kinematics.py` και
`p2108b-clearance.py`. Κανένα αποτέλεσμα δεν εγκρίνει πλήρη κασέτα, stop,
gas strut, firmware ή αγορά.

## P2-108c — πλήρες bench CAD

Το `p2108c-bench.scad` είναι το αυτοτελές πλήρες assembly μετά τα φυσικά
PASS των coupons. Το `export-p2108c-hold.sh` εξάγει στο
`stl-p2108c-hold/` και τρέχει τα μόνιμα gates. Τα meshes είναι **HOLD FOR
PRINT REVIEW** και δεν αποτελούν άδεια εκτύπωσης φερόντων. Τα μη μετρημένα
footprints G14/G15/G19/AZ1 παραμένουν ρυθμιζόμενες διεπαφές FIT-CHECK.

## P2-108d — πραγματικοί A1, πλήρες actuator stack

Το `p2108d-real-wheel-bench.scad` αντικαθιστά το mass-only dummy του
P2-108c με τους δύο πραγματικούς A1 στις θέσεις της P2-40, static-only
P2-106c-derived adapters και πλήρες FIT0186 / 20T-20T / GT2-160 / KFL08 /
Tr8 stack. Το `export-p2108d-hold.sh` εξάγει στο `stl-p2108d-hold/` και
τρέχει όλα τα μόνιμα gates. Όλα τα meshes είναι **HOLD — ΜΗΝ ΤΥΠΩΣΕΙΣ**.
Η αναφορά είναι `docs/mechanism/p2-108d-real-wheel-bench-el.md`.

## P2-108e — διορθωμένο bench και πλήρης σκηνή ρομπότ

Το `p2108e-real-wheel-bench.scad` διορθώνει τον GT2-160 σε 80T/C60,
μεταφέρει άρθρωση/cheeks έξω από τους A1, κλείνει όλες τις πραγματικές
επαφές και αφήνει ανοικτό διάδρομο Ø66. Περιλαμβάνει V-οδηγά 345 mm και
μετρημένα G14/KFL08/switch/AS5600 με magnet Ø4×2. Το
`p2108e-full-robot-scene.scad` είναι η ενημερωμένη δεύτερη σκηνή.

`export-p2108e-hold.sh` παράγει 18 review STL με inventory/bed gate:
**HOLD — ΜΗΝ ΤΥΠΩΣΕΙΣ**. Το collision gate ελέγχει 1.617 ζεύγη/γωνίες και
περνά −3°/0°/+20°, μαζί με τη σάρωση μπάλας. Αναφορά:
`docs/mechanism/p2-108e-corrected-bench-el.md`.

Μετά το physical PASS του P2-106d, η P2-108e εισάγει απευθείας την κοινή
`p240-final-wheel-flange.scad`: socket Ø40,4 και 4×Ø6,8/PCD62,4 με M6×22.
Το PCD58 και οι radial slots παραμένουν μόνο στα παγωμένα ιστορικά coupons.
