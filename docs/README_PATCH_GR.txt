PATCH 10 — BINARY BATCH TEST TRACE

Σκοπός
------
Μειώνει δραστικά τον χρόνο UNO Q -> PC μετά το τέλος του test, χωρίς αλλαγή
στο control, στη MKS, στο FOC, στο PI, στα ramps ή στο τελικό plotting.

Αλλαγή transport
-----------------
Πριν: ένα binary USB frame για κάθε telemetry sample.
Τώρα: έως 4 πλήρη samples μέσα σε κάθε CRC-protected binary frame.

Για trace 307 samples:
- πριν: περίπου 307 USB frames
- τώρα: περίπου 77 USB frames

Τα samples παραμένουν πλήρη και με την ίδια σειρά. ACK, NACK, STOP, faults
και events εξακολουθούν να προηγούνται από το επόμενο data batch.

Protocol
--------
Προστίθεται FrameType TELEMETRY_BATCH = 3.
Payload:
  sample_count:u8
  sample[0..count-1], 15 bytes ανά sample
Μέγιστο count ανά frame: 4.
CRC16 και COBS framing παραμένουν όπως στο Patch 9.

Αναμενόμενο hardware αποτέλεσμα
-------------------------------
Μετά το μηδενισμό του motor target, το TEST_DATA_END και το plot πρέπει να
εμφανίζονται αισθητά γρηγορότερα. Για ~300 samples η καθυστέρηση δεν πρέπει
να είναι δεκάδες δευτερόλεπτα.
