# Τι διαφέρει από το αναμενόμενο

> **Κατάσταση 2026-12-02:** η πρόταση εγκρίθηκε και υλοποιήθηκε σε CAD/STL.
> Το επόμενο και μοναδικό επιτρεπόμενο print βήμα είναι το rail/corner coupon.
> Βλ. [P2-97g CAD + coupon](p2-97g-cad-coupon-el.md). Το υπόλοιπο κείμενο
> παραμένει ως ιστορικό της pre-CAD απόφασης.

1. Το τυπωμένο `p297_logic_box` δεν είναι απλώς «στενό»: το μόνιμο rear
   cable channel στο `X=-64…-52`, `Y=±11` τέμνει τη διαδρομή εισαγωγής των
   carriers από το ανοικτό `−X`. Η φωτογραφία φυσικής δοκιμής επιβεβαιώνει
   ότι το carrier δεν μπορεί να καθίσει όπως προβλέπει το CAD. Η νέα λύση
   επομένως αντικαθιστά **και το box και τα τρία παλιά carriers**· δεν είναι
   παραλλαγή των παλιών rails.
2. Το πραγματικό Pi 5 δεν έχει το envelope γυμνής πλακέτας/official cooler.
   Είναι μεταλλική θήκη **90×70×42 mm**, με USB dongle `+25 mm`, πάνω και
   πλευρικούς αεραγωγούς. Το κάτω επίπεδο χρειάζεται τουλάχιστον `42+10 =
   52 mm` από την επιφάνεια στήριξης μέχρι το επόμενο στερεό εμπόδιο.
3. Η side-by-side διάταξη δεν είναι `60+56=116 mm`: μετράται πλέον κατά `Y`
   ως `60+70=130 mm`. Αυτό χωρά στο εσωτερικό πλάτος περίπου 180 mm του
   envelope 138×190, με τις μακριές πλευρές κατά `X` και όλες τις service
   θύρες προς το ανοικτό `−X`.
4. Το ύψος **82 mm μπορεί να διατηρηθεί ονομαστικά για την P2-100**, με
   προτεινόμενο upper-frame underside στο `Z+58`, board underside στο
   `Z+67,2` και JST PA side-entry κορυφή περίπου `Z+75,8`: μένουν περίπου
   **6,2 mm** μέχρι `Z+82`. Δεν είναι ακόμη physical-fit approval, επειδή
   λείπουν το πάχος και οι πάνω/κάτω προεξοχές της σημερινής perfboard.
5. Οι φωτογραφίες δείχνουν ότι η μεταλλική θήκη έχει ports στη στενή πίσω
   όψη και αερισμό πάνω/πλάγια. Το USB Wi-Fi δεν πρέπει να μείνει κρυμμένο
   μέσα στο μεταλλικό/tower envelope: προβλέπεται extension και strain relief
   προς εξωτερική, ψηλή θέση, αλλά η τελική βάση κεραίας δεν σχεδιάζεται εδώ.

# P2-97g — πρόταση νέου logic box, πριν από CAD/STL

## 1. Απόφαση και σταθερά interfaces

Προτείνεται νέο `p297g_logic_box` και δύο νέα αφαιρούμενα trays:

- `p297g_mega_pi_tray`: κάτω κοινό tray για Mega + μελλοντικό adapter και
  Pi 5 σε μεταλλική θήκη·
- `p297g_perf_pcb_tray`: επάνω κοινό tray/frame για τη σημερινή perfboard και
  τη μελλοντική P2-100 80×120, pattern 75×115.

Τα `p297_logic_box`, `p297_mega_carrier`, `p297_perf_carrier` και
`p297_pi5_carrier` παραμένουν ιστορικά και δεν τροποποιούνται.

Παραμένουν ακριβώς σταθερά:

- εξωτερικό envelope `138×190 mm` και, στην παρούσα πρόταση, ύψος `82 mm`·
- κάτω γλώσσα/αυλάκι και τέσσερις θέσεις Ruthex προς το power box·
- επάνω γλώσσα/αυλάκι και θέσεις Ruthex προς `p299_panel_collar`·
- panel keep-outs, ειδικά L-beam `X=-69…-49` και όλα τα ribs·
- global Z του collar, του C1 pedestal και το scan plane `Z=419,8 mm`.

Οι εικόνες της πρότασης είναι:

- [`p2-97g-new-logic-box-plan.svg`](../images/p2-97g-new-logic-box-plan.svg) —
  κάτοψη των δύο επιπέδων, service routes και airflow·
- [`p2-97g-new-logic-box-section.svg`](../images/p2-97g-new-logic-box-section.svg)
  — τομή 82 mm, προτεινόμενα datums και το conditional perfboard gate.

## 2. Κάτω επίπεδο — Mega + Pi 5

### 2.1 Κάτοψη και στερέωση

Προτεινόμενο planning envelope κάτω tray: περίπου `126×150×3,2 mm`, με
περιμετρικό frame/ribs και μεγάλα ανοίγματα, όχι συμπαγής πλάκα.

| Assembly | Planning envelope | Θέση / φορά | Στερέωση |
|---|---:|---|---|
| Mega 2560 + ακρυλική θήκη | περίπου 110×60×16 mm, 18 mm στο USB-B | μακριά πλευρά κατά X, USB-B προς −X | φωλιά με end stops και δύο clamp tabs στα case edges· όχι φόρτιση των headers |
| Μελλοντικός Mega adapter | ~13 mm πάνω από τα headers, συνολικό Mega stack ~29–31 mm | πάνω από Mega, right-angle IDC προς −X/πλάι | μέσω των Mega headers και αποστατών του adapter· δικό του strain relief για ribbon |
| Pi 5 μεταλλική θήκη | **90×70×42 mm** | μακριά πλευρά κατά X, Ethernet/USB προς −X | φωλιά με δύο fixed lips + δύο αφαιρούμενους clamp bars· όχι M2.5 |
| USB dongle | +25 mm από την πίσω όψη | μέσα/έξω από το ανοικτό −X service volume | extension ή direct service envelope χωρίς να γίνεται tray retainer |

Κατά `Y`, Mega 60 mm + Pi 70 mm = 130 mm. Προτείνεται κενό 12…18 mm
μεταξύ τους και τουλάχιστον 15 mm συνολικά προς τα δύο side lattices. Οι
τελικές θέσεις καθορίζονται μετά από 1:1 mock-up με τα πραγματικά plugs.

### 2.2 Ψύξη

Το Pi χρειάζεται καθαρό κατακόρυφο plenum **10 mm** πάνω από τη μεταλλική
θήκη. Το επάνω tray είναι open frame πάνω από αυτή τη ζώνη και δεν επιτρέπεται
cross-rib, cable bundle ή ribbon επάνω από τους διαγώνιους αεραγωγούς.

Η ροή είναι:

`side lattice → πλευρικός αεραγωγός Pi / πάνω plenum → απέναντι side lattice`.

Δεν κατευθύνεται προς το Mega και δεν χρησιμοποιεί το ανοικτό −X ως μοναδική
εισαγωγή. Thermal gate: πραγματικό OAK/perception workload με panel κλειστό,
καταγραφή CPU temperature, fan/throttle state και δοκιμή σε ακινησία.

## 3. Επάνω επίπεδο — κοινό perfboard/P2-100 tray

Το upper tray είναι περιμετρικό frame, όχι κλειστή πλάκα. Χρησιμοποιεί το
ίδιο pattern `75×115 mm` και δέχεται:

- τη σημερινή perfboard, με καλώδια/κολλήσεις από κάτω μέσα στα ανοίγματα του
  frame·
- τη μελλοντική P2-100, με JST PA side-entry προς `−X` ή προς τα side service
  lanes και χωρίς top-entry connector.

Προτεινόμενα local-Z datums, από το κάτω interface του logic box:

| Datum / envelope | Z (mm) | Περιθώριο |
|---|---:|---|
| πάνω επιφάνεια κάτω tray | +6,0 | planning datum, όχι CAD release |
| κορυφή Pi case | +48,0 | 42 mm πάνω από tray |
| κάτω επιφάνεια upper frame | +58,0 | 10 mm καθαρό plenum |
| πάνω επιφάνεια upper frame | +61,2 | frame 3,2 mm |
| κάτω επιφάνεια board | +67,2 | 6 mm standoff |
| P2-100 board top | +68,8 | με PCB 1,6 mm |
| JST PA side-entry top envelope | περίπου +75,8 | 7 mm πάνω από PCB |
| box top interface | +82,0 | περίπου 6,2 mm nominal υπόλοιπο |

Για τη σημερινή perfboard ζητούνται από τον χρήστη:

1. πάχος πλακέτας `t_board`·
2. μέγιστη προεξοχή `h_bottom` καλωδίων/κολλήσεων κάτω από την πλακέτα·
3. μέγιστη προεξοχή `h_top` εξαρτήματος/connector πάνω από την πλακέτα·
4. επιθυμητό/υπάρχον standoff και πλήρης μάζα με τα καλώδια που θα
   υποστηρίζονται από το tray.

Με το προτεινόμενο board underside `Z+67,2` και 2 mm service margin:

- `h_bottom` πρέπει να είναι ≤ περίπου **4 mm** για να μη βρει στο frame·
- `t_board + h_top` πρέπει να είναι ≤ περίπου **12,8 mm** για να μείνει κάτω
  από `Z+80` εκτός των χαρτογραφημένων collar/rib keep-outs.

Αν κάποια τιμή αποτύχει, **δεν ξεκινά CAD**. Οι επιλογές είναι:

| Επιλογή | Τι αλλάζει | Επίπτωση |
|---|---|---|
| A — κρατάμε 82 mm | μεγαλύτερα local cut-outs, χαμηλότερα standoffs ή low-profile connectors μόνο όπου επιτρέπουν οι πραγματικές προεξοχές | προτιμώμενη· διατηρεί panel/LiDAR/URDF/sim αμετάβλητα |
| B — προσωρινή perfboard εκτός upper tray | η P2-100 κρατά το 82 mm layout, αλλά η perfboard χρειάζεται εξωτερικό προσωρινό fixture για bench/drive test | δεν ικανοποιεί common-tray service ως μόνιμη λύση |
| C — αύξηση logic-box κατά ΔH | collar, panel και C1 ανεβαίνουν κατά ΔH, εκτός αν μειωθεί ισόποσα το pedestal | χωρίς αντιστάθμιση: scan plane `419,8+ΔH`, αλλαγές URDF, sim, cable lengths και collision gates· με αντιστάθμιση: νέο pedestal strength/printability/cable-chute validation |

Δεν προτείνεται τώρα αλλαγή ύψους: η P2-100 περνά ονομαστικά και η perfboard
χρειάζεται πρώτα μέτρηση.

## 4. Cable/service architecture

Το νέο box **δεν έχει κανένα κεντρικό rear channel ή post** στο sweep volume.
Οι διαδρομές μένουν σε πλευρικές λωρίδες και στο ανοικτό `−X`:

| Διαδρομή | Πορεία | Κανόνας |
|---|---|---|
| 50-way IDC, 63,5 mm | πλατιά κατακόρυφη λωρίδα κοντά σε side wall, από Mega adapter προς upper P2-100 | όχι fold, όχι ανάμεσα στα δύο trays, provisional bend R≥10 mm μέχρι datasheet |
| Pi↔Mega USB | κοντό U-loop στο rear service edge | δύο tie points, καμία φόρτιση USB-B |
| OAK USB / C1 adapter USB | ξεχωριστή πλευρική λωρίδα | μακριά από Pi airflow και IDC ejectors |
| Pi power / Ethernet | απευθείας προς −X, με ανεξάρτητα strain reliefs | πρόσβαση σε RJ45 latch και power plug χωρίς αφαίρεση box |
| USB Wi-Fi extension | από Pi προς −X και μετά ψηλά εξωτερικά του tower | κεραία/adapter έξω από το μεταλλικό enclosure· τελική βάση μετά από RF test |

Προβλέπονται ζεύγη οπών δεματικών στα δύο side frames. Κανένα cable tie δεν
περνά από το tray sweep και κανένα harness δεν λειτουργεί ως μηχανικό
retainer.

## 5. Rails, συγκράτηση και νέο μόνιμο sweep gate

Προτεινόμενη συγκράτηση:

- κάτω βαρύτερο tray: δύο captive M3 στο rear edge σε εσωτερικά Ruthex bosses,
  συν front end-stops και anti-lift lips·
- επάνω tray: ένα captive M3 rear retainer και δύο anti-rattle lands·
- οι clamps των assemblies είναι ανεξάρτητοι από τη συγκράτηση του tray.

Νέο μόνιμο acceptance gate για κάθε removable tray:

1. ορίζεται το πλήρες occupied envelope του tray, των clamps, fasteners και
   των parts που παραμένουν πάνω του κατά το service·
2. γίνεται continuous translational sweep κατά X από πλήρως έξω μέχρι seated,
   με sampling αρκετά πυκνό ώστε να μην παρακάμπτεται λεπτό rib/beam·
3. απαιτείται **0 mm³ intersection σε κάθε θέση**, όχι μόνο στα endpoints·
4. upper sweep: lower tray και assemblies installed, harnesses disconnected
   και δεμένα στις side parking θέσεις·
5. lower sweep: upper tray αφαιρεμένο, όπως ορίζει η service sequence·
6. το gate τρέχει επιπλέον του static full-scene gate: ακριβώς **48 υπάρχοντα
   collision pairs, κανένα νέο**.

## 6. Συναρμολόγηση και service

Μελλοντική σειρά συναρμολόγησης:

1. coupon rail + γωνία tray και φυσικός έλεγχος fit/clearance·
2. τοποθέτηση νέου box στις αμετάβλητες κάτω seam/Ruthex θέσεις και έλεγχος
   του αμετάβλητου `p299_panel_collar` επάνω·
3. συναρμολόγηση Mega/Pi και clamps έξω από το box, σύνδεση των rear-facing
   plugs, εισαγωγή lower tray, captive M3 και side strain reliefs·
4. συναρμολόγηση perfboard ή P2-100 έξω από το box, εισαγωγή upper tray,
   captive M3, μετά σύνδεση IDC/PA·
5. thermal run, bench test και πρώτο drive test.

Service σειρά: power off → disconnect upper harnesses → λύσιμο/αφαίρεση upper
tray → parking των καλωδίων στα side ties → disconnect lower rear plugs →
λύσιμο δύο captive M3 → αφαίρεση lower tray. Το box μένει βιδωμένο στο stack.

## 7. Μάζα και χρόνος εκτύπωσης — planning μόνο

Η σημερινή baseline είναι:

- `p297_logic_box`: 256,7 g / 6,52 h·
- τρία carriers μαζί: 97,4 g / 2,73 h·
- σύνολο αντικαθιστώμενου set: **354,1 g / 9,25 h**.

Χωρίς CAD/STL δεν υπάρχει watertight volume. Με την ίδια documented μέθοδο
(PETG 1,27 g/cm³, 40 g/h, +0,10 h handling ανά STL), ο στόχος/εύρος είναι:

| Νέο part | Planning μάζα | Planning χρόνος |
|---|---:|---:|
| `p297g_logic_box` | 245…285 g | 6,23…7,23 h |
| `p297g_mega_pi_tray` | 55…75 g | 1,48…1,98 h |
| `p297g_perf_pcb_tray` | 30…45 g | 0,85…1,23 h |
| **σύνολο** | **330…405 g** | **8,55…10,43 h** |
| rail/corner coupon | 5…12 g | 0,23…0,40 h |

Αυτό είναι budget, όχι acceptance result. Μετά το CAD οι τιμές
αντικαθίστανται από STL volume και τελικά από το πραγματικό slicer profile.

## 8. Gates μετά από έγκριση — δεν εκτελέστηκαν

Μετά από έγκριση της πρότασης και παραλαβή των εκκρεμών μετρήσεων:

- νέο CAD μόνο με νέα ονόματα `p297g_*`·
- export box, δύο trays και coupon·
- `check-stl-printability.sh` σε όλα τα STL·
- continuous insertion/removal sweep gate για κάθε tray, 0 mm³ σε όλη τη
  διαδρομή·
- static scene gate 48 υπάρχοντα pairs, κανένα νέο·
- physical coupon πριν από ολόκληρο box·
- 1:1 mock-up πραγματικών cases/plugs πριν από πλήρη εκτύπωση.

**ΣΤΑΜΑΤΑ εδώ:** η παρούσα αλλαγή είναι μόνο πρόταση και δύο διαγράμματα.
Δεν δημιουργείται ή τροποποιείται SCAD/STL/G-code. Περιμένουμε έγκριση,
μετρήσεις perfboard και μαζών, και αργότερα bench + πρώτο drive test.
