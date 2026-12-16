τι διαφέρει από το αναμενόμενο

# P2-100d — DigiKey THT/harness procurement gate

> **Superseded note (P2-100e, 2026-12-14):** το stop-gate της τρύπας IDC
> 1,00/1,10 mm έκλεισε με απόφαση χρήστη **χωρίς αλλαγή PCB**.
> Η τρέχουσα απόφαση και ο νέος live stock έλεγχος βρίσκονται στο
> [`p2-100e-jst-pa-availability-el.md`](p2-100e-jst-pa-availability-el.md).

Ο έλεγχος της 2026-12-14 **σταμάτησε πριν δημιουργηθεί importable καλάθι**.
Δεν δημιουργήθηκε το `hardware/pcb/p2-100/p2-100-digikey-cart.csv`, επειδή
θα ήταν ελλιπές αλλά θα έμοιαζε έτοιμο για αγορά. Υπάρχουν δύο ανεξάρτητα
stop-gates:

1. Τα υποχρεωτικά `S11B-PASK-2`, `S13B-PASK-2`, `S14B-PASK-2` και
   `S15B-PASK-2` δεν είναι σε stock στη DigiKey. Δεν βρέθηκε in-stock
   ισοδύναμο side-entry JST PA με **ίδιο αριθμό pins και ίδιο footprint**.
2. Τα προτεινόμενα Würth IDC headers είναι ηλεκτρικά και λειτουργικά σωστά,
   αλλά το επίσημο recommended hole είναι **1,10 mm**, ενώ και τα δύο
   υπάρχοντα KiCad footprints έχουν **1,00 mm plated drill**. Δεν θεωρούνται
   footprint-verified χωρίς πραγματικό pin-fit coupon ή αλλαγή PCB, η οποία
   απαγορεύεται σε αυτή τη φάση.

Άρα: **STOP — ΚΑΜΙΑ ΠΑΡΑΓΓΕΛΙΑ / ΚΑΝΕΝΑ UPLOAD.** Τα PCB και τα Gerber δεν
τροποποιήθηκαν.

## Έλεγχος board-mounted connectors απέναντι στα footprints

### JST PA side-entry στην κύρια PCB

Το επίσημο `SxxB-PASK-2` drawing και τα footprints συμφωνούν στα παρακάτω:

- μία σειρά, pitch 2,00 mm,
- side-entry/right-angle THT,
- signal holes 0,80 mm,
- δύο locating holes 1,20 mm,
- housing `PAP-xxV-S` με ακριβώς ίδιο πλήθος κυκλωμάτων.

| Ref | Pins | PCB header | Cable housing | Footprint | Stock gate |
|---|---:|---|---|---|---|
| J31 | 3 | S03B-PASK-2 | PAP-03V-S | PASS | header in stock |
| J5 | 4 | S04B-PASK-2 | PAP-04V-S | PASS | header in stock |
| J6 | 5 | S05B-PASK-2 | PAP-05V-S | PASS | header in stock |
| J7 | 6 | S06B-PASK-2 | PAP-06V-S | PASS | header in stock |
| J8 | 7 | S07B-PASK-2 | PAP-07V-S | PASS | header in stock |
| J2 | 8 | S08B-PASK-2 | PAP-08V-S | PASS | header in stock |
| J11 | 9 | S09B-PASK-2 | PAP-09V-S | PASS | header in stock |
| J12 | 10 | S10B-PASK-2 | PAP-10V-S | PASS | header in stock |
| J13 | 11 | S11B-PASK-2 | PAP-11V-S | PASS | **STOP: header 0 stock** |
| J21 | 12 | S12B-PASK-2 | PAP-12V-S | PASS | header in stock |
| J22 | 13 | S13B-PASK-2 | PAP-13V-S | PASS | **STOP: header 0 stock** |
| J23 | 14 | S14B-PASK-2 | PAP-14V-S | PASS | **STOP: header 0 stock** |
| J30 | 15 | S15B-PASK-2 | PAP-15V-S | PASS | **STOP: header 0 stock; housing also unavailable** |

Τα `J24` 16-pin και `J40` 10-pin είναι DNP στο Rev 1 και δεν ανήκουν στο
καλάθι. Κάθε `PAP-xxV-S` είναι το επίσημο mating housing του αντίστοιχου
`SxxB-PASK-2`. Η συμβατότητα mating είναι PASS· η διαθεσιμότητα δεν είναι.

### IDC ribbon chain

| Θέση | Προτεινόμενο MPN | Μηχανικός έλεγχος | Αποτέλεσμα |
|---|---|---|---|
| Main PCB J1 | Würth 61205022121 | 2×25, 2,54 mm, horizontal/right-angle, keyed, short latch/ejectors. PCB: 50×1,00 mm signal holes και 2×2,69 mm προαιρετικές mounting holes. Drawing: 1,10 mm signal holes και χωρίς χρήση των PCB mounting holes. | **STOP: drill mismatch 1,00/1,10 mm** |
| Mega adapter J1 | Würth 61205021621 | 2×25, 2,54 mm, vertical shrouded/keyed. PCB: 50×1,00 mm. Drawing: 1,10 mm. | **STOP: drill mismatch 1,00/1,10 mm** |
| Cable ends | Würth 61205023021 | 2×25 IDC socket, strain relief, 2,54 mm contact grid, για 28 AWG / 1,27 mm-conductor-pitch ribbon. | PASS και με τα δύο headers |
| Ribbon | 3M 3365/50 300SF | 50 conductors, 28 AWG, conductor pitch 1,27 mm, red pin-1 stripe. | PASS με 61205023021 |

Το `61205022121` ήταν διαθέσιμο (DigiKey `732-5441-ND`, 89 τεμ. στο
snapshot) και το `61205021621` επίσης (DigiKey `732-5402-ND`, 165 τεμ.),
αλλά το stock δεν αναιρεί την απόκλιση οπής. Το socket `61205023021` και το
ribbon είναι συμβατά ηλεκτρικά/μηχανικά με τη σειρά WR-BHD.

### Source-select JP1

Το footprint είναι vertical 1×3, pitch 2,54 mm, drill 1,00 mm. Ένα κοινό
0,64 mm square-pin header και 2,54 mm shunt είναι footprint-compatible, αλλά
δεν προστέθηκε σε καλάθι επειδή το συνολικό cart έχει ήδη STOP.

## Έλεγχος ρεύματος harness

Τα επιμέρους PCB load harness δεν ξεπερνούν 0,5 A από τον σχεδιασμό:

- encoder rail: `F1 = 0,25 A hold` συνολικά,
- BTS logic rail: `F2 = 0,20 A hold` συνολικά,
- sensor rail: `F3 = 0,20 A hold` συνολικά,
- panel inputs/LED και μεμονωμένα logic/signal conductors: σαφώς κάτω από
  0,5 A.

Υπάρχουν όμως **δύο aggregate conductors που μπορούν θεωρητικά να ξεπεράσουν
0,5 A** πριν από τα τρία polyfuses:

1. `J31` pin 1 (`EXT_5V_RAW`) και pin 2 (GND return), όταν το JP1 επιλέγει
   EXT: μέγιστο άθροισμα hold `0,25 + 0,20 + 0,20 = 0,65 A`.
2. Τα ribbon conductors `MEGA_5V` και GND, όταν το JP1 επιλέγει MEGA: το ίδιο
   θεωρητικό aggregate 0,65 A περνά από μεμονωμένους 28 AWG αγωγούς.

Σύμφωνα με την εντολή του χρήστη **δεν προστέθηκε κανένα καλώδιο**. Για το
J31 πρέπει να χρησιμοποιηθεί ξεχωριστά 22 AWG ή παχύτερο για το ζεύγος
5V/GND (300 mm ανά αγωγό, 0,6 conductor-m συνολικά). Το Mega-feed μέσω ενός
28 AWG ribbon pair δεν πρέπει να θεωρηθεί εγκεκριμένο για συνεχή 0,65 A χωρίς
bench current measurement/derating· προτιμάται το EXT feed για το πλήρες
φορτίο.

## Είδη που αφαιρέθηκαν όπως ζητήθηκε

- κανένα signal/5V wire,
- κανένα Dupont/jumper extension wire,
- tie-wraps και labels,
- ferrules E0508,
- Samtec/stackable Mega headers,
- θερμοσυστελλόμενο και FASTON από τη DigiKey λίστα.

## Generic/local λίστα

Για ένα adapter και ένα πλήρες spare set, όλα με long tail/πόδι τουλάχιστον
10 mm και αφού επιβεβαιωθεί το πραγματικό stack height:

- 1×8 stackable female: **10 τεμ.** (J101, J103, J106, J107, J108 ×2),
- 1×10 stackable female: **2 τεμ.** (J102 ×2),
- 2×18 stackable female: **2 τεμ.** (J104 ×2),
- adhesive dual-wall heat-shrink 3:1: ένα μικρό assorted set,
- insulated female FASTON 2,8 mm: μετά από μέτρηση των πραγματικών tabs,
  6 ενεργά + 4 spares,
- 22 AWG κόκκινο/μαύρο για J31: μόνο αν το υπάρχον 24–26 AWG δεν
  χρησιμοποιηθεί στο aggregate feed.

## Κόστος και δωρεάν αποστολή

Δεν δίνεται τελικό σύνολο και δεν επιβεβαιώνεται υπέρβαση ορίου, επειδή δεν
υπάρχει πλήρες, αγοράσιμο καλάθι. Η DigiKey Greece αναφέρει δωρεάν αποστολή
από **€75** και €25 μεταφορικά κάτω από το όριο. Ο έλεγχος πρέπει να
επαναληφθεί στο checkout με το τελικό stock και τη φορολογική μεταχείριση· ο
ΦΠΑ Ελλάδας που χρησιμοποιείται για planning είναι 24%.

## Τι απαιτείται για να αρθεί το STOP

1. Επιλογή προμήθειας εκτός DigiKey για τα τέσσερα ακριβή JST PA headers
   (και το PAP-15), ή έγκριση αναμονής/MOQ. Δεν υπάρχει ασφαλές same-footprint
   DigiKey substitute σε stock.
2. Φυσικό fit-test των `61205022121` και `61205021621` σε 1,00 mm plated
   coupon/ίδιο drill πριν αγοραστούν, ή μελλοντική διόρθωση των PCB footprints
   σε 1,10 mm. Στην παρούσα εργασία PCB/Gerber δεν αλλάζουν.
3. Νέο live stock/price refresh και μόνο τότε δημιουργία του importable
   `p2-100-digikey-cart.csv`, υπολογισμός συνόλου με 24% ΦΠΑ και έλεγχος
   ορίου €75.

## Πηγές

- [JST PA official drawing](https://www.jst.fr/core/file.get?path=doc%2Fjst%2Ffamily%2Fpdf%2Fepaf1.pdf)
- [DigiKey S11B-PASK-2 — not stocked](https://www.digikey.com/en/products/detail/jst-sales-america-inc/S11B-PASK-2/926762)
- [DigiKey S13B-PASK-2 — not stocked](https://www.digikey.com/en/products/detail/jst-sales-america-inc/S13B-PASK-2/926764)
- [DigiKey PAP-14V-S / S14B availability](https://www.digikey.com/en/products/detail/jst-sales-america-inc/PAP-14V-S/759986)
- [DigiKey PAP-15V-S / S15B availability](https://www.digikey.com/es/products/detail/jst-sales-america-inc/PAP-15V-S/759987)
- [Würth 61205022121 drawing](https://www.we-online.com/components/products/datasheet/61205022121.pdf)
- [DigiKey 61205021621](https://www.digikey.gr/en/products/detail/w%C3%BCrth-elektronik/61205021621/4846951)
- [DigiKey 61205023021](https://www.digikey.gr/en/products/detail/w%C3%BCrth-elektronik/61205023021/4846956)
- [DigiKey 3M 3365/50](https://www.digikey.gr/en/products/detail/3m/3365-50-300SF/15256)
- [DigiKey Greece shipping threshold](https://www.digikey.gr/)
