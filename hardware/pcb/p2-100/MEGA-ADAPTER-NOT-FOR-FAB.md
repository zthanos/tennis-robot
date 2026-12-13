# MEGA ADAPTER — NOT FOR FAB

Το `p2-100-mega-adapter.kicad_pcb` είναι μόνο placement study. Δεν είναι
routed και το DRC δεν είναι καθαρό. Ο right-angle IDC 2×25 με ejectors έχει
περίγραμμα περίπου 83,96 × 18,78 mm και συγκρούεται με τα πλήρη Mega headers,
το κεντρικό ICSP και/ή τις οπές στήριξης μέσα στο περίγραμμα Mega R3.

Δεν δημιουργούνται Gerbers ή drill ZIP πριν επιλεγεί μία από τις λύσεις:

1. κατακόρυφος IDC 2×25 στον adapter,
2. ξεχωριστή μικρή IDC daughterboard,
3. μεγαλύτερος adapter/carrier εκτός περιγράμματος Mega, ή
4. μείωση των απαιτούμενων Mega headers.

Η προτεινόμενη λύση είναι η 1, εφόσον το ribbon bend και το διαθέσιμο ύψος
επιβεβαιωθούν με πραγματικό connector. Διαφορετικά, προτιμάται η 2.
