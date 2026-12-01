COMP SCI 640 Lab 4
Group 13

Firmware reference
d742bab59d64864a908a1eb0c0cbbcdb51c02c68
All checkpoints are available as PlatformIO environments in this project.

Setup
-----
Use two Heltec WiFi LoRa 32 V3 boards. The AP receives application data
at 192.168.4.1 and the client sends it. Group 13 uses CS640-A4-13.
The firmware uses the same Wi-Fi settings and eight-slot receiver queue
for every trial.

Extract the ZIP and open the folder containing platformio.ini in
PlatformIO. List serial ports with:

    pio device list

Close the monitor before flashing. Select the environment for each
board explicitly. For example, on the client at COM5:

    pio run -e client_step5 -t upload --upload-port COM5
    pio device monitor -p COM5 -b 115200 -f log2file

On the AP, use its own serial port and the matching ap environment.
Use the same monitor baud rate and keep both raw captures. Open the
monitors before each recorded reset. Hold the client in reset while
resetting the AP, then release the client after AP_READY appears.
Save the original logs even if a transfer stops early.

Checkpoint targets
------------------
Run                    Client target                AP target
Q1                     client                       ap
Q2 normal              client_step2                 ap_step2
Q2 DATA 3 loss         client_step2_loss            ap_step2_loss
Q2 corrupt ACK 20      client_step2_corrupt_ack     ap_step2_corrupt_ack
Q3 fast                client_step3_fast            ap_step3_fast
Q3 slow                client_step3_slow            ap_step3_slow
Q3 slow with pause     client_step3_slow_fill       ap_step3_slow_fill
Q4                     client_step4                 ap_step4
Q5 all conditions      client_step5                 ap_step5

Q1 waits two seconds after READY and sends 20 messages. DATA 20 has
a 17-byte payload. Q2 uses a four-packet window and a 500 ms timeout.
Each Q2 fault target injects the named fault once.

Q3 sends 32 messages. Fast reads use zero delay and slow reads use
100 ms. The slow-fill targets pause reads until the eight-slot queue
fills. The report plot uses the regular slow capture, with no initial
pause. The slow-fill capture is included as a separate check.

For Q4, wait for the client to receive ACK 8, window 0, with zero
outstanding DATA. Type r once in the AP serial monitor. The AP makes
one read. The client drops the first ACK (8,1), and the AP repeats the
update on its 500 ms timer. The AP resumes reads after accepting DATA 9.
Keep both boards running through ACK 32 and the AP verification.

Q5 trials
---------
Flash the Q5 targets once. Reset both boards for each trial. Keep the
board positions, Wi-Fi configuration, eight sender slots, eight AP
slots, and both 500 ms timers unchanged. At TRIAL_READY, enter one
trial ID in the AP serial monitor:

    F1, F2, F3    Fast receiver, zero delay and zero injected loss
    S1, S2, S3    Slow receiver, 100 ms delay and zero injected loss
    L1, L2, L3    Fast receiver, 5% injected DATA loss using xorshift32

The AP passes the trial ID to the client. The L seeds are 334869549,
2654435769, and 3285377520, respectively. Each trial transfers 512
messages, with 746077 application bytes for a complete transfer.

Wait for the client and AP results. Type s on the AP to save the final
counter snapshot. For a failed trial, take the final AP snapshot when
the client reports the failure so the partial measurements are saved.
Wait for snapshot=final before resetting either board.

Report and data
---------------
report_lab4.pdf is the report. Rebuild the editable source with
pdflatex report_lab4.tex twice so the figure reference resolves.
Keep the photo file alongside report_lab4.tex and the figure under
artifacts/ when compiling.

logs/ contains the original board captures. Earlier interrupted AP
and terminal captures are in logs/interrupted/. The Q5 client log
contains both series. The complete comparison uses the second series
starting at line 170 in logs/Q5-client.txt and the paired AP log.

With Python 3, regenerate the Q5 CSV and comparison table:

    python tools/q5_results.py logs artifacts/Q5-trials.csv --start-line Q5-client.txt=170

With Python 3 and Matplotlib, regenerate the Q3 figure:

    python tools/plot_q3.py logs/Q3-ap-slow.txt artifacts/Q3-queue-window.pdf --run 1

The nine CSV rows record their source filenames and line numbers.
The measurements in the report, plot, and CSV are from the two boards.
