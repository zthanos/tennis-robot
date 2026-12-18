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
