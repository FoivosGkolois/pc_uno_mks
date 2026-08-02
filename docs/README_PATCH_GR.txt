PATCH 9 — PC/UNO Q PROTOCOL EFFICIENCY

Στόχος
- Να σταματήσει το συνεχές, περιττό ASCII telemetry προς το PC.
- Να παραμείνουν άμεσα τα commands, ACK/NACK, STOP και faults.
- Να μεταφέρονται τα test samples ως μικρά CRC-protected binary frames.

Νέα ροή
- Commands και state events: ASCII, event-based.
- Test trace: compact binary frames, ένα frame ανά sample.
- Link diagnostics: compact binary latest-value frame, χωρίς ουρά backlog.
- Εκτός test: δεν γίνεται συνεχές live sample streaming.
- Στο loop διαβάζονται πρώτα PC commands και μετά γίνεται USB output.

Δεν αλλάζει
- MKS firmware.
- CONTROL_CMD 100 Hz UNO Q -> MKS.
- FOC / PI / ramps / safety flow.
- Test capture στα 100 Hz και τελικό plot.

Tests
- Python unit tests: 80/80 PASS.
- UNO Q host compile: PASS.
- UNO R4 WiFi host compile: PASS.
- Python syntax compile: PASS.
- static_check.py: όλα τα communication/safety checks PASS. Μόνο το ήδη υπάρχον
  check "Default effort is zero" αποτυγχάνει επειδή το current user_settings.json
  έχει μη μηδενικό effort· το patch δεν αλλάζει user settings.
