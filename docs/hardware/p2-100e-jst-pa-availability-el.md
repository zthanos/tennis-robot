τι διαφέρει από το αναμενόμενο

# P2-100e — Ζωντανός έλεγχος διαθεσιμότητας JST PA

> **Ενημέρωση P2-100f — 2026-12-14:** ο χρήστης αποφάσισε να αναβάλει το
> housing `PAP-15V-S` του J30 FLYWHEEL_EXP μέχρι την αγορά των υλικών
> flywheel τον Ιανουάριο. Το header `S15B-PASK-2(LF)(SN)` αγοράζεται τώρα.
> Δεν αλλάζει PCB/Gerber. Το προηγούμενο procurement STOP για το
> `PAP-15V-S` δεν μπλοκάρει πλέον το σημερινό THT/harness cart, αλλά η
> γραμμή παραμένει καταγεγραμμένη ως εκκρεμότητα Ιανουαρίου.

Η αρχική απόκλιση από το P2-100d ήταν ότι τα τέσσερα μεγάλα side-entry
headers υπάρχουν στον εξουσιοδοτημένο δίαυλο της Mouser, ενώ το
`PAP-15V-S` δεν είχε επιβεβαιωμένο κανάλι παράδοσης στην Ελλάδα εντός
14 ημερών. Αυτό το εύρημα παραμένει χρήσιμο για την αγορά Ιανουαρίου,
αλλά δεν αποτελεί πλέον blocker της τρέχουσας παραγγελίας λόγω της
παραπάνω απόφασης χρήστη.

**Ιστορική απάντηση του P2-100e:** όχι ακόμη με επιβεβαιωμένη παράδοση
στην Ελλάδα εντός δύο εβδομάδων από αποκλειστικά εξουσιοδοτημένους
διανομείς. Δεν λείπει εξάρτημα από την αγορά· λείπει επιβεβαιωμένο
κανάλι αποστολής του `PAP-15V-S` προς Ελλάδα.

Ο έλεγχος έγινε στις 2026-12-14 (Europe/Athens). Οι τιμές Mouser παρακάτω
είναι τιμές μονάδας για MOQ 1, με προσθήκη 24% ΦΠΑ Ελλάδας. Οι
διαθεσιμότητες μπορεί να μεταβληθούν πριν από παραγγελία.

## Ζωντανό snapshot

| MPN | Διανομέας | Stock / MOQ | Τιμή με 24% ΦΠΑ | Αποστολή / ETA Ελλάδας | Αποτέλεσμα |
|---|---|---:|---:|---|---|
| `S11B-PASK-2(LF)(SN)` | [Mouser](https://www.mouser.de/en/ProductDetail/JST-Commercial/S11B-PASK-2LFSN) | 225 / 1 | €0,903/τεμ. | Global DC → Ελλάδα, DDP shipping method, συνήθως 2–3 ημέρες | PASS |
| `S13B-PASK-2(LF)(SN)` | [Mouser](https://www.mouser.de/en/ProductDetail/JST-Commercial/S13B-PASK-2LFSN) | 270 / 1 | €1,002/τεμ. | όπως πάνω | PASS |
| `S14B-PASK-2(LF)(SN)` | [Mouser](https://www.mouser.de/en/ProductDetail/JST-Commercial/S14B-PASK-2LFSN) | 0 τώρα, 194 expected 2026-12-15 / 1 | €1,047/τεμ. | 2–3 ημέρες μετά την παραλαβή, αν δεν μετακινηθεί η ημερομηνία | PASS με μικρό schedule risk |
| `S15B-PASK-2(LF)(SN)` | [Mouser](https://www.mouser.de/en/ProductDetail/JST-Commercial/S15B-PASK-2LFSN) | 164 / 1 | €0,991/τεμ. | Global DC → Ελλάδα, DDP shipping method, συνήθως 2–3 ημέρες | PASS |
| `PAP-15V-S` | [Mouser](https://www.mouser.de/en/ProductDetail/JST-Commercial/PAP-15V-S) | 0 / 1; 489 expected 2027-01-26 | €0,242/τεμ. | πάνω από 6 εβδομάδες | FAIL για το όριο 2 εβδομάδων |
| `PAP-15V-S` | [RS France](https://fr.rs-online.com/web/p/boitiers-de-connecteurs-pour-circuits-imprimes/4766906) / [RS Germany](https://de.rs-online.com/web/p/steckergehause-und-stecker/4766906) | 80 FR / 350 DE, MOQ 10 | €11,07/πακέτο 10 με ελληνικό ΦΠΑ | stock εντός ΕΕ, αλλά τα τοπικά checkout δεν δέχονται διεύθυνση Ελλάδας· export μόνο με προσφορά | STOCK PASS, shipping-to-GR NOT CONFIRMED |
| `PAP-15V-S` | [DigiKey Greece](https://www.digikey.gr/en/products/detail/jst-sales-america-inc/PAP-15V-S/759987) | 0, available-to-order με factory lead 16 εβδομάδων | €0,08883/τεμ. μόνο στα 30.000 τεμ. | 16+ εβδομάδες | FAIL |
| `APAPA22K203` | [DigiKey](https://www.digikey.com/en/products/detail/jst-sales-america-inc/APAPA22K203/9917383) | πάνω από 15.000 / 1 | περ. €0,331/τεμ. με ΦΠΑ στην ποσότητα 50 | συνήθως έως 48 h με FedEx DDP | PASS· δεν λείπει από DigiKey |

Το `(LF)(SN)` είναι η lead-free/tin-plated εμπορική σήμανση του ίδιου JST
MPN. Δεν αλλάζει pin count, pitch, side-entry orientation, locating holes ή
footprint.

## Έλεγχος διανομέων με τη ζητούμενη προτεραιότητα

- TME, Farnell, Reichelt, Conrad και Misumi EU: δεν βρέθηκε δημόσια
  αγοράσιμη καταχώρηση για τα ακριβή `S11/S13/S14/S15B-PASK-2` ή
  το `PAP-15V-S`.
- RS EU: το `PAP-15V-S` είναι πράγματι σε stock. Η [RS Greece](https://gr.rsdelivers.com/)
  δεν επιστρέφει τον κωδικό `476-6906`, ενώ οι όροι RS France
  περιορίζουν το online checkout σε διευθύνσεις Γαλλίας/Κορσικής.
  Export προς Ελλάδα ζητά προσφορά, με δημοσιευμένο ελάχιστο €150
  χωρίς ΦΠΑ για export αποστολή από RS France.
- DigiKey: δωρεάν αποστολή από **€75**, αλλιώς €25. Για τον κανόνα
  “καμία χρέωση στην πόρτα” πρέπει να επιλεγεί **FedEx freight-prepaid DDP**.
  UPS/DHL εμφανίζονται ως CPT και δεν περνούν τον κανόνα.
- Mouser Greece: DDP διατίθεται σε επιλεγμένη μέθοδο αποστολής και
  δωρεάν αποστολή από **€75**. Κάτω από το όριο το ζωντανό checkout
  υπολογίζει την αποστολή· δεν υπάρχει δημοσιευμένη σταθερή τιμή.

## Κόστος του συνδυασμού ελάχιστων παραγγελιών

Για δύο τεμάχια από κάθε header (1 robot + 1 spare), το γνωστό υποσύνολο
της Mouser είναι **€7,89 με ΦΠΑ**. Το RS pack των 10 `PAP-15V-S` είναι
**€11,07 με ΦΠΑ**. Γνωστό σύνολο εξαρτημάτων: **€18,96**.

Δεν δίνεται ψευδές grand total: το κόστος/χρόνος RS export προς Ελλάδα
δεν είναι δημοσιευμένος και το Mouser checkout υπολογίζει μεταφορικά κάτω
από €75. Η λύση είναι οι headers να μπουν στο ευρύτερο THT/harness cart που
ξεπερνά τα €75, όχι να πληρωθούν μεταφορικά για τέσσερις γραμμές.

## AliExpress

Ο χρήστης το ενέκρινε ως fallback. Παραμένει μη εξουσιοδοτημένος δίαυλος,
χωρίς εγγύηση γνησιότητας JST, lot traceability ή CoC. Η δημόσια αναζήτηση
δεν έδωσε listing που να επιβεβαιώνει ταυτόχρονα exact `PAP-15V-S`, παράδοση
στην Ελλάδα έως 2026-12-28 και τελική τιμή με ΦΠΑ. Επομένως δεν μετράει
ως λύση του 14-day gate. [Αναζήτηση AliExpress](https://www.aliexpress.com/w/wholesale-PAP%252d15V%252dS.html).

## Εναλλακτικές αν το `PAP-15V-S` δεν εξασφαλιστεί

Οι παρακάτω είναι **μόνο προτάσεις για μελλοντική αναθεώρηση**. Δεν
αλλάζουν το τρέχον PCB/Gerber.

1. `S16B-PASK-2(LF)(SN)` + `PAP-16V-S`, με pin 16 NC. Το 16-pin header είχε 60
   τεμ. στη Mouser και τιμή €0,826 χωρίς ΦΠΑ. Επίπτωση: νέο 16-pin
   footprint, +2 mm μήκος στην άκρη της PCB, νέο harness housing και νέο
   clearance/DRC/fit gate. Η σηματοδότηση δεν αλλάζει.
2. Διάσπαση του 15-pin σε `S08B-PASK-2` + `S07B-PASK-2`, με μεγάλη σήμανση
   και διαφορετικό χρώμα/ετικέτα στο harness. Και οι δύο pin counts είναι
   ευρέως διαθέσιμοι στη Mouser. Επίπτωση: δύο connectors/δύο housings,
   περισσότερο board-edge μήκος και routing, νέα net mapping, DRC, fit και
   harness documentation. Είναι πιο ανθεκτικό στη διαθεσιμότητα, αλλά έχει
   μεγαλύτερο κίνδυνο λάθους σύνδεσης.

## IDC — κλειστή απόφαση

Η τρύπα 1,00 mm παραμένει **χωρίς αλλαγή** για τα 0,64 mm IDC pins, όπως
αποφασίστηκε. Τα Würth `61205022121`, `61205021621` και `61205023021` μπαίνουν
στη λίστα. Δεν αλλάζει PCB ή Gerber.

## Απόφαση χρήστη / τρέχουσα κατάσταση

- Επιλέχθηκε αναμονή για το `PAP-15V-S` έως τον Ιανουάριο και κοινή αγορά
  με τα υπόλοιπα υλικά flywheel.
- Το `S15B-PASK-2(LF)(SN)` παραμένει στη σημερινή παραγγελία.
- Δεν εγκρίνεται substitution ούτε αλλαγή PCB/Gerber.
- Τον Ιανουάριο πρέπει να επαναληφθεί stock/price/DDP check για ακριβώς
  `PAP-15V-S` πριν κλείσει το flywheel harness.

**STOP — καμία αγορά ή upload χωρίς τον τελικό έλεγχο του χρήστη.**

## Πηγές κανόνων αποστολής

- [Mouser Greece: DDP και δωρεάν αποστολή από €75](https://gr.mouser.com/en/cs/localsites/)
- [Mouser: τυπική παράδοση 2–3 ημερών](https://nl.mouser.com/en/new-customers/)
- [DigiKey Greece: €75/€25, FedEx DDP και UPS/DHL CPT](https://www.digikey.gr/en/help-support/delivery-information/delivery-time-and-cost)
- [RS France delivery/export terms](https://fr.rs-online.com/web/content/a-propos-rs/sommaire/conditions-generales-vente-professionnels)
- [JST PA official family drawing](https://www.jst.fr/core/file.get?path=doc%2Fjst%2Ffamily%2Fpdf%2Fepa0125.pdf)
