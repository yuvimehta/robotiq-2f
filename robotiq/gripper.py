"""
Driver to control Robotiq grippers via Modbus RTU protocol.

Dependencies:
    MinimalModbus: https://pypi.org/project/MinimalModbus/
"""

import time
import serial
import binascii
import minimalmodbus as mm


class RobotiqGripper(mm.Instrument):
    """Instrument class for Robotiq grippers (2F85, 2F140, HandE, ...).

    Communicates via Modbus RTU protocol (via RS232 or RS485), using the
    *MinimalModbus* Python module.

    Args:
        portname (str): port name (e.g. ``/dev/ttyUSB0`` on Linux)
        slaveaddress (int): slave address in the range 1 to 247

    Implemented with these function codes (in decimal):

    ==================  ====================
    Description         Modbus function code
    ==================  ====================
    Read registers      3
    Write registers     16
    ==================  ====================

    For more information on gripper communication please check the gripper
    manual on the Robotiq website:
    https://robotiq.com/support/2f-85-2f-140
    """

    def __init__(self, portname, slaveaddress=9, debug=True):
        """Create a RobotiqGripper object used to control Robotiq grippers
        using the Modbus RTU protocol over a USB/RS-485 connection.

        Parameters
        ----------
        portname : str
            Name of the serial port where the gripper is connected.
            Typically ``/dev/ttyUSB0`` on Linux.  You may need to grant
            access with ``sudo chmod 666 /dev/ttyUSB0``.
        slaveaddress : int
            Modbus slave address of the gripper (usually 9).
        """
        mm.Instrument.__init__(self, portname, slaveaddress=9)
        self.serial.baudrate = 115200
        self.serial.bytesize = 8
        self.serial.parity = serial.PARITY_NONE
        self.serial.stopbits = 1
        self.serial.timeout = 0.2

        self.debug = debug
        self.mode = mm.MODE_RTU
        self.clear_buffers_before_each_transaction = True

        self.processing = False
        self.timeOut = 10

        self.registerDic = {}
        self._buildRegisterDic()

        self.paramDic = {}
        self.readAll()

        self.closemm = None
        self.closebit = None

        self.openmm = None
        self.openbit = None

        self._aCoef = None
        self._bCoef = None

        self._initiate()

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _buildRegisterDic(self):
        """Build a dictionary with comments explaining each register variable.

        The dictionary is organised in two levels: keys are variable names,
        values are dictionaries mapping each possible variable value to a
        human-readable comment.
        """
        # Input register variables
        self.registerDic.update(
            {
                "gOBJ": {},
                "gSTA": {},
                "gGTO": {},
                "gACT": {},
                "kFLT": {},
                "gFLT": {},
                "gPR": {},
                "gPO": {},
                "gCU": {},
            }
        )
        print(self.registerDic)

        # gOBJ
        gOBJdic = self.registerDic["gOBJ"]
        gOBJdic[0] = "Fingers are in motion towards requested position. No object detected."
        gOBJdic[1] = "Fingers have stopped due to a contact while opening before requested position. Object detected opening."
        gOBJdic[2] = "Fingers have stopped due to a contact while closing before requested position. Object detected closing."
        gOBJdic[3] = "Fingers are at requested position. No object detected or object has been lost / dropped."

        # gSTA
        gSTAdic = self.registerDic["gSTA"]
        gSTAdic[0] = "Gripper is in reset ( or automatic release ) state. See Fault Status if Gripper is activated."
        gSTAdic[1] = "Activation in progress."
        gSTAdic[3] = "Activation is completed."

        # gGTO
        gGTOdic = self.registerDic["gGTO"]
        gGTOdic[0] = "Stopped (or performing activation / automatic release)."
        gGTOdic[1] = "Go to Position Request."

        # gACT
        gACTdic = self.registerDic["gACT"]
        gACTdic[0] = "Gripper reset."
        gACTdic[1] = "Gripper activation."

        # kFLT
        kFLTdic = self.registerDic["kFLT"]
        for i in range(256):
            kFLTdic[i] = i

        # gFLT
        gFLTdic = self.registerDic["gFLT"]
        for i in range(256):
            gFLTdic[i] = i
        gFLTdic[0] = "No fault (LED is blue)"
        gFLTdic[5] = "Priority faults (LED is blue). Action delayed, activation (reactivation) must be completed prior to performing the action."
        gFLTdic[7] = "Priority faults (LED is blue). The activation bit must be set prior to action."
        gFLTdic[8] = "Minor faults (LED continuous red). Maximum operating temperature exceeded, wait for cool-down."
        gFLTdic[9] = "Minor faults (LED continuous red). No communication during at least 1 second."
        gFLTdic[10] = "Major faults (LED blinking red/blue) - Reset required. Under minimum operating voltage."
        gFLTdic[11] = "Major faults (LED blinking red/blue) - Reset required. Automatic release in progress."
        gFLTdic[12] = "Major faults (LED blinking red/blue) - Reset required. Internal fault; contact support@robotiq.com."
        gFLTdic[13] = "Major faults (LED blinking red/blue) - Reset required. Activation fault, verify that no interference or other error occurred."
        gFLTdic[14] = "Major faults (LED blinking red/blue) - Reset required. Overcurrent triggered."
        gFLTdic[15] = "Major faults (LED blinking red/blue) - Reset required. Automatic release completed."

        # gPR
        gPRdic = self.registerDic["gPR"]
        for i in range(256):
            gPRdic[i] = "Echo of the requested position for the Gripper: {}/255".format(i)

        # gPO
        gPOdic = self.registerDic["gPO"]
        for i in range(256):
            gPOdic[i] = "Actual position of the Gripper obtained via the encoders: {}/255".format(i)

        # gCU
        gCUdic = self.registerDic["gCU"]
        for i in range(256):
            current = i * 10
            gCUdic[i] = "The current is read instantaneously from the motor drive, approximate current: {} mA".format(current)

        # Output register variables
        self.registerDic.update(
            {"rARD": {}, "rATR": {}, "rGTO": {}, "rACT": {}, "rPR": {}, "rFR": {}, "rSP": {}}
        )

    @staticmethod
    def _extractKBits(integer, position, nbrBits):
        """Extract *nbrBits* bits starting at *position* from *integer*.

        Parameters
        ----------
        integer : int
            Source integer (treated as a binary number).
        position : int
            Position of the first (least-significant) bit to extract.
        nbrBits : int
            Number of bits to extract.

        Returns
        -------
        int
            Integer representation of the extracted bits.
        """
        binary = bin(integer)[2:]
        end = len(binary) - position
        start = end - nbrBits + 1
        extractedBits = binary[start: end + 1]
        return int(extractedBits, 2)

    def _intToHex(self, integer, digits=2):
        """Convert an integer to a zero-padded hexadecimal string.

        Parameters
        ----------
        integer : int
            Value to convert.
        digits : int
            Minimum number of hex digits in the result (zero-padded).

        Returns
        -------
        str
            Hexadecimal string representation.
        """
        hexadecimal = hex(integer)[2:]
        return "0" * (digits - len(hexadecimal)) + hexadecimal

    # ------------------------------------------------------------------
    # Register I/O
    # ------------------------------------------------------------------

    def readAll(self):
        """Read all gripper status registers and populate :attr:`paramDic`."""
        self.paramDic = {}

        registers = self.read_registers(2000, 3)

        # Register 2000 – first byte: gripperStatus
        gripperStatusReg0 = bin(registers[0])[2:].zfill(16)[:8]
        self.paramDic["gOBJ"] = gripperStatusReg0[0:2]   # Object detection
        self.paramDic["gSTA"] = gripperStatusReg0[2:4]   # Gripper status
        self.paramDic["gGTO"] = gripperStatusReg0[4:6]   # Action status (echo of rGTO)
        self.paramDic["gACT"] = gripperStatusReg0[7]     # Activation status

        # Register 2001 – first byte: fault status, second byte: position request echo
        faultStatusReg2 = bin(registers[1])[2:].zfill(16)[:8]
        self.paramDic["kFLT"] = faultStatusReg2[0:4]    # Universal controller
        self.paramDic["gFLT"] = faultStatusReg2[4:]     # Fault

        posRequestEchoReg3 = bin(registers[1])[2:].zfill(16)[8:]
        self.paramDic["gPR"] = posRequestEchoReg3        # Echo of requested position

        # Register 2002 – first byte: position, second byte: current
        positionReg4 = bin(registers[2])[2:].zfill(16)[:8]
        self.paramDic["gPO"] = positionReg4              # Actual position

        currentReg5 = bin(registers[2])[2:].zfill(16)[8:]
        self.paramDic["gCU"] = currentReg5               # Motor current

        for key, value in self.paramDic.items():
            self.paramDic[key] = int(value, 2)

    # ------------------------------------------------------------------
    # Activation / reset
    # ------------------------------------------------------------------

    def reset(self):
        """Reset the gripper (clears any previous activation)."""
        self.write_registers(1000, [0, 0, 0])

    def activate(self):
        """Activate the gripper (no-op if already activated)."""
        self.processing = True
        self.write_registers(1000, [256, 0, 0])

        time_ini = time.time()
        while True:
            self.readAll()
            gSTA = self.paramDic["gSTA"]
            if (time.time() - time_ini) > self.timeOut:
                self.processing = False
                print("Activation never ended. Time out.")
                break
            elif gSTA == 3:
                self.processing = False
                print("Activation completed")
                break

    def resetActivate(self):
        """Reset then activate the gripper.

        During this operation the gripper will open and close.
        """
        self.reset()
        self.activate()

    # ------------------------------------------------------------------
    # Motion commands
    # ------------------------------------------------------------------

    def goTo(self, position, speed=255, force=255):
        """Move to *position* (0–255) at the given *speed* and *force*.

        Parameters
        ----------
        position : int
            Target position in the range 0 (open) to 255 (closed).
        speed : int
            Gripper speed, 0–255.
        force : int
            Gripper force, 0–255.

        Returns
        -------
        tuple[bool, int]
            ``(object_detected, final_position)`` where *object_detected* is
            ``True`` if the fingers stopped due to contact.

        Raises
        ------
        ValueError
            If *position* is out of range.
        TimeoutError
            If the motion does not complete within :attr:`timeOut` seconds.
        """
        if position > 255:
            raise ValueError("Maximum position is 255")

        self.processing = True
        self.write_registers(
            1000,
            [
                int("00001001" + "00000000", 2),
                position,
                int(self._intToHex(speed) + self._intToHex(force), 16),
            ],
        )

        start = time.time()
        while True:
            self.readAll()
            gOBJ = self.paramDic["gOBJ"]
            if gOBJ in (1, 2):
                self.processing = False
                return True, self.paramDic["gPO"]
            if gOBJ == 3:
                self.processing = False
                return False, self.paramDic["gPO"]
            if (time.time() - start) > self.timeOut:
                self.processing = False
                raise TimeoutError("Motion timeout without object detection")
            time.sleep(0.02)

    def goTomm(self, positionmm, speed=255, force=255):
        """Move to *positionmm* millimetres opening.

        Requires prior :meth:`calibrate` call.

        Parameters
        ----------
        positionmm : float
            Desired opening in mm.
        speed : int
            Gripper speed, 0–255.
        force : int
            Gripper force, 0–255.

        Returns
        -------
        tuple[bool, float]
            ``(object_detected, final_position_mm)``
        """
        if self.openmm is None or self.closemm is None:
            raise RuntimeError("Calibrate the gripper before using mm positioning.")
        if positionmm > self.openmm:
            raise ValueError("The maximum opening is {} mm".format(self.openmm))

        position = int(self._mmToBit(positionmm))
        object_detected, position = self.goTo(position, speed, force)
        return object_detected, self._bitTomm(position)

    # ------------------------------------------------------------------
    # Position / current readback
    # ------------------------------------------------------------------

    def getPositionCurrent(self):
        """Read the current position and motor current directly from register 2002.

        Returns
        -------
        tuple[int, int]
            ``(position_bits, current_bits)`` where 1 current bit ≈ 10 mA.
        """
        registers = self.read_registers(2002, 1)
        register = self._intToHex(registers[0], digits=4)
        position = int(register[:2], 16)
        current = int(register[2:], 16)
        return position, current

    def getPositionmm(self):
        """Return the current gripper opening in mm.

        Requires prior :meth:`calibrate` call.

        Returns
        -------
        float
            Current opening in mm.
        """
        position = self.getPositionCurrent()[0]
        return self._bitTomm(position)

    # ------------------------------------------------------------------
    # Calibration
    # ------------------------------------------------------------------

    def calibrate(self, closemm, openmm):
        """Calibrate the gripper for mm-based positioning.

        Moves the gripper to both extremes to measure the bit values that
        correspond to *openmm* and *closemm*, then computes the linear
        conversion coefficients.

        Parameters
        ----------
        closemm : float
            Physical opening (mm) when the gripper is fully closed.
        openmm : float
            Physical opening (mm) when the gripper is fully open.
        """
        self.closemm = closemm
        self.openmm = openmm

        self.goTo(0)
        self.openbit = self.getPositionCurrent()[0]
        obit = self.openbit

        self.goTo(255)
        self.closebit = self.getPositionCurrent()[0]
        cbit = self.closebit

        self._aCoef = (closemm - openmm) / (cbit - obit)
        self._bCoef = (openmm * cbit - obit * closemm) / (cbit - obit)

    # ------------------------------------------------------------------
    # Unit conversion helpers
    # ------------------------------------------------------------------

    def _mmToBit(self, mm_val):
        """Convert a mm opening to the corresponding bit value."""
        return (mm_val - self._bCoef) / self._aCoef

    def _bitTomm(self, bit):
        """Convert a bit opening to the corresponding mm value."""
        return self._aCoef * bit + self._bCoef

    # ------------------------------------------------------------------
    # Diagnostics and Initialization
    # ------------------------------------------------------------------
    def _initiate(self):
        self.resetActivate()
        self.calibrate(0, 40)
        # open the gripper to avoid the gripper is in the way
        self.openGripper()

    def printInfo(self):
        """Print all gripper register values with descriptions to stdout."""
        self.readAll()
        for key, value in self.paramDic.items():
            print("{} : {}".format(key, value))
            description = self.registerDic[key].get(value, "Unknown value: {}".format(value))
            print(description)


    # ------------------------------------------------------------------
    # basic functions
    # ------------------------------------------------------------------    

    def closeGripper(self, speed=255, force=100):
        """Close the gripper fully.

        Parameters
        ----------
        speed : int
            Gripper speed, 0–255.
        force : int
            Gripper force, 0–255.

        Returns
        -------
        tuple[bool, str]
            ``(success, message)``.
        """
        try:
            object_detected, _ = self.goTo(255, speed, force)
        except TimeoutError as e:
            return False, "Motion timed out: {}".format(e)
        except Exception as e:
            return False, "Unexpected error during motion: {}".format(e)

        self.readAll()
        gFLT = self.paramDic["gFLT"]
        gPO  = self.paramDic["gPO"]

        # --- major fault means gripper did not operate correctly ---
        if gFLT >= 10:
            fault_desc = self.registerDic["gFLT"].get(gFLT, "Unknown fault code: {}".format(gFLT))
            return False, "Major fault after close. gFLT={} — {}".format(gFLT, fault_desc)

        # --- object detected: fingers stopped on something ---
        if object_detected:
            return True, "Object detected at position {}.".format(gPO)

        # --- fully closed, nothing in the way ---
        return True, "Gripper closed to position {}, no object detected.".format(gPO)
    
    def openGripper(self, speed=255, force=255):
        """Open the gripper fully.

        Parameters
        ----------
        speed : int
            Gripper speed, 0–255.
        force : int
            Gripper force, 0–255.

        Returns
        -------
        tuple[bool, str]
            ``(success, message)``.
        """
        try:
            _, _ = self.goTo(0, speed, force)
        except TimeoutError as e:
            return False, "Motion timed out: {}".format(e)
        except Exception as e:
            return False, "Unexpected error during motion: {}".format(e)

        self.readAll()
        gFLT = self.paramDic["gFLT"]
        gPO  = self.paramDic["gPO"]

        # --- major fault means gripper did not open correctly ---
        if gFLT >= 10:
            fault_desc = self.registerDic["gFLT"].get(gFLT, "Unknown fault code: {}".format(gFLT))
            return False, "Major fault after open. gFLT={} — {}".format(gFLT, fault_desc)

        return True, "Gripper opened to position {}.".format(gPO)
