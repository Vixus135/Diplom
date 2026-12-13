# COMAU manuals from `manuals/manual`

Source directory: https://github.com/Vixus135/Diplom/tree/manuals/manual
Raw LFS objects were downloaded from `https://media.githubusercontent.com/media/Vixus135/Diplom/manuals/manual/<file>` because GitHub raw returned Git LFS pointer files.

Files in the directory:
- `_lb-rc-r1c_4-stm_en.pdf` — R1C-4 Control technical/safety/service manual.
- `_lb-rc-rebel_s-stm_en.pdf` — Robot Rebel-S6 technical/service manual.
- `cd_rebel.pdf` — C5E/robot documentation file.
- `info of motor for axes.txt` — motor parameter export.
- `lb-0-0-pdl-tp5.pdf` — PDL2 Programming Language manual.
- `lb-rc-c5e-motion-tp5_en.pdf` — C5E motion programming manual.
- `lb-rc-c5e-uso-r1c_en.pdf` — R1C-4/C5E user/operation manual.

## Verified facts from extracted text

### Rebel-S6

In `_lb-rc-rebel_s-stm_en.pdf`, table 2.2 lists for Rebel-S6-0.75: Axis 3 stroke `-50 mm / +150 mm` and speed `1300 mm/s`. The manual illustrations label `+150` at the upper position and `-50` at the lower position. The manual also contains axis 3/4 calibration procedures and describes the axis 3 recirculating ball screw.

### R1C-4 interfaces and remote mode

`_lb-rc-r1c_4-stm_en.pdf` contains sections for:
- R1C-4 User Input/Output;
- Profinet and EtherNet/IP field bus options;
- remote automatic mode signals and system variables;
- remote DRIVE ON, START, HOLD and DRIVE OFF procedures;
- connection of a PC through Ethernet;
- WinR1C and diagnostics.

The R1C-4 manual states that the controller can be an Ethernet network node for remote updates/diagnostics. It lists Ethernet RJ45 and optional fieldbus interfaces, including Profinet and EtherNet/IP. This does not by itself define a ROS 2 or arbitrary TCP command protocol.

The R1C-4 manual describes safety interlocks, remote mode, line PLC control, emergency stop, gates and controlled stop. Remote mode must be treated as a controller/safety operating state, not as a permission for an arbitrary application to bypass safety.

### PDL2 capabilities

`lb-0-0-pdl-tp5.pdf` includes predefined/system variables:
- `$CRNT_DATA` — Current Arm data;
- `$MTR_CURR` — Motor current;
- `$NET_C_CNFG`, `$NET_C_HOST`, `$NET_C_USER`, `$NET_C_PASS`, `$NET_I_INT`, `$NET_I_STR`, `$NET_R_STR`, `$NET_S_INT` — Ethernet/network setup and information;
- `$REMOTE`, `$REM_I_STR`, `$REM_TUNE` — remote functionality/connection information;
- `$ARM_SPACE` and interference-region/system-variable groups;
- alarm, I/O and status variable groups.

The same PDL2 manual contains `Socket use via PDL2`. It states that the Ethernet port can transfer data through TCP or UDP sockets. TCP provides delivery guarantee with non-predictable transfer time; UDP is faster but delivery is not guaranteed. Socket use requires the `PDL2 Read/Write on TCP/IP` software option. It documents TCP client/server operation, file channels `NETT:` and `NETU:`, and `DV_CNTRL` codes for TCP connect/disconnect.

This is the first confirmed path for a custom telemetry/command bridge candidate: a PDL2 program can implement an application protocol over a TCP/UDP socket if the relevant software option and controller configuration are present. The exact command set, safety state machine and installed options must be verified on the actual controller before implementing physical commands.

### User/WinR1C manual

`lb-rc-c5e-uso-r1c_en.pdf` contains WinR1C PC interface sections, Ethernet point-to-point and local-network connection, remote mode, alarm page, I/O configuration, and permissions. It describes remote mode as external equipment controlling program execution. It also lists status/alarm information and remote inputs such as START, HOLD, DRIVE OFF and REMOTE state.

### Motor export

`info of motor for axes.txt` contains motor/brake and thermal parameter records. Confirmed examples include holding-brake rated current and torque, engaging/release delays, motor stall/rated/peak torque, torque constant, stall/rated/peak current, and maximum winding temperature. These are useful for the MuJoCo/diagnostics audit but do not establish gearbox ratios, joint-side torque limits, screw lead or a controller communications protocol.

## Engineering boundary

The manuals substantially improve the evidence base: the controller supports Ethernet and optional fieldbus/PDL2 TCP/UDP socket features, and R1C-4 has a defined remote mode with safety signals. They still do not provide a ready ROS 2 driver or prove that the target physical controller has the TCP/IP option enabled. The project must remain simulation/mock/read-only until the actual R1C-4 option/license, IP configuration, PDL2 program, message format, watchdog and safety validation are confirmed.
