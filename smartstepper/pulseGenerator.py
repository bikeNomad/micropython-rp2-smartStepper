# -*- coding: utf-8 -*-

"""Pulse generator."""

import array
import rp2
import machine
import micropython
from micropython import const

SM_FREQ = const(10_000_000)  # Hz

# PIO0 register addresses for direct hardware manipulation.
_PIO0_XOR = const(0x50201000)  # XOR alias for atomic bit toggle
_SHIFTCTRL_OFF = const(0x0D0)  # SM0_SHIFTCTRL offset; +_SM_STRIDE per SM
_SM_STRIDE = const(0x18)
_FJOIN_RX_BIT = const(1 << 30)

# mov y, null: opcode 101, dest Y (010), op none, source NULL (011).
# Written straight to SMx_INSTR. sm.exec() stalls the state machine for the
# whole call, which stretches one step period at cruise.
_MOV_Y_NULL = const(0xA043)
_SM0_INSTR = const(0x502000D8)  # PIO0 SM0_INSTR; +_SM_STRIDE per SM
_PIO0_IRQ = const(0x50200030)  # write 1 to clear that SM's irq flag

# PIO0 TX DREQ indices for rp2.DMA.pack_ctrl(treq_sel=...)
# Values 0-3 are identical on RP2040 and RP2350.
_PIO0_TX_DREQ = (0, 1, 2, 3)

# PIO0 TX FIFO addresses (PIO0 base 0x50200000 + TXFn byte offset)
# Identical on RP2040 and RP2350.
_PIO0_TXF_ADDR = (0x50200010, 0x50200014, 0x50200018, 0x5020001C)

# DMA channel register block. TRANS_COUNT is the programmed transfer length.
_DMA_BASE = const(0x50000000)
_DMA_STRIDE = const(0x40)
_DMA_TRANS_COUNT = const(0x08)


class PulseGenerator:
    """Pulses generator

    Uses State Machines 0-3 on PIO0. Each instance claims the next
    available SM (up to 4 total). The DMA channel is claimed from the
    MicroPython pool independently of the SM number.
    """

    _num = 0 - 1

    def __init__(self, pin):
        """ """
        PulseGenerator._num += 1
        if PulseGenerator._num > 3:
            raise RuntimeError("Too many PulseGenerator instances")

        self._pin = pin
        self._smNum = PulseGenerator._num  # capture at init; class var may change later

        self._pulseLength = 0
        self._sequence = None  # live DMA buffer; kept alive so GC cannot move it
        self._seqSpare = (
            None  # idle buffer filled while the live one is still streaming
        )

        self._dma = rp2.DMA()
        self._dma.active(False)

        self._sm = rp2.StateMachine(
            self._smNum, self._pioCode, freq=SM_FREQ, sideset_base=pin
        )
        self._sm.irq(self._pulseLengthISR)
        self._sm.active(1)

    @staticmethod
    @rp2.asm_pio(sideset_init=rp2.PIO.OUT_LOW)
    def _pioCode():
        """

        In the routine, OSR contains pulseLength setpoint, and Y nbPulses counter.
        X is used as pulseLength counter for each pulse. Y is decremented until 0.
        """
        # fmt: off
        # Get input values (pulseLength, nbPulses)
        # Blocking
        label("top")

        pull(block).side(0)     # 0 pull pulseLength from TX FIFO to OSR; set output LOW
        mov(x, osr)             # 1 store pulseLength to X

        # Update freq
        mov(isr, x)             # 2 store pulseLength to ISR
        push(noblock)           # 3 push back pulseLength in RX FIFO and clear ISR
        irq(rel(0))             # 4 notify ARM a new pulseLength is available

        # Cancel if pulseLength is 0
        mov(y, osr)             # 5 store pulseLength to Y
        pull(block)             # 6 pull nbPulses from TX FIFO to OSR
        jmp(not_y, "top")       # 7 jump to 'top' if Y is zero (pulseLength = 0 → end-of-sequence sentinel)
        mov(y, osr)             # 8 store nbPulses to Y
        mov(osr, x)             # 9 store back pulseLength to OSR

        # Start pulsing (square)
        label("start")

        mov(x, osr).side(1)     # 10 put previously saved pulseLength to counter; set output HIGH
        label("loopHigh")
        jmp(x_dec, "loopHigh")  # 11 loop if pulseLength is non 0; decrement pulseLength counter in all cases

        mov(x, osr).side(0)     # 12 put previously saved pulseLength to counter; set output LOW
        label("loopLow")
        jmp(x_dec, "loopLow")   # 13 loop if pulseLength is non 0; decrement pulseLength counter in all cases

        jmp(y_dec, "start")     # 14 loop if nbPulses is non 0; decrement nbPulses counter in all cases

        wrap()                  # loop to 'top'
        # fmt: on

    def _pulseLengthISR(self, smId):
        """Drain the full RX FIFO and keep the most recent pulseLength.

        MicroPython coalesces multiple PIO IRQ events into a single handler
        call. Without draining, the FIFO can fill (max 4 entries) while the
        sentinel push(noblock) silently drops its value, leaving _pulseLength
        non-zero forever. Draining all entries on each call prevents overflow
        and ensures the sentinel 0 is always captured.
        """
        while self._sm.rx_fifo() > 0:
            self._pulseLength = self._sm.get()

    @property
    def moving(self):
        """True while the motor is running.

        DMA finishes writing to the PIO TX FIFO before the PIO has consumed
        all segments — up to 2 segments can be buffered.  Relying solely on
        dma.active() would declare the move finished while the motor is still
        pulsing, causing the next moveTo() to corrupt direction and position.

        _pulseLength is set to 0 by the ISR only when the PIO processes the
        end-of-sequence sentinel, so it is the true "motion complete" signal.
        Combining both covers the full timeline:
          - DMA active: dma.active() is True
          - DMA done, PIO draining FIFO: _pulseLength is still non-zero
          - Sentinel consumed: ISR sets _pulseLength = 0 → False
        After stop(), both are explicitly cleared, so moving returns False.
        """
        return self._dma.active() or self._pulseLength != 0

    @property
    def freq(self):
        """Return current frequency."""
        try:
            freq = round(SM_FREQ / self._pulseLength / 2)
        except ZeroDivisionError:
            freq = 0

        return freq

    def _clearFifos(self):
        """Clear both PIO FIFOs without touching the state machine.

        Toggles SHIFTCTRL.FJOIN_RX twice, the pico-sdk pio_sm_clear_fifos
        pattern. X/Y/OSR and the program counter are left alone, so a segment
        that is already in its delay loops keeps generating the current edge.
        """
        xor_addr = _PIO0_XOR + _SHIFTCTRL_OFF + self._smNum * _SM_STRIDE
        machine.mem32[xor_addr] = _FJOIN_RX_BIT
        machine.mem32[xor_addr] = _FJOIN_RX_BIT

    @micropython.native
    def _buildSequence(self, points):
        """Build a DMA-ready word array from (freq, nbPulses) pairs.

        Writes into the spare buffer so a sequence that DMA is still reading
        is not overwritten. The returned count includes one 0 pulseLength
        sentinel and excludes any unused tail of a reused buffer.
        """
        need = len(points) * 2 + 2
        sequence = self._seqSpare
        if sequence is None or len(sequence) < need:
            sequence = array.array("I", bytearray(need * 4))
        i = 0
        for freq, nbPulses in points:
            if nbPulses < 1:  # guard: 0-pulse segments wrap to 0xFFFFFFFF
                continue
            sequence[i] = round(SM_FREQ / freq / 2)
            sequence[i + 1] = nbPulses - 1
            i += 2
        sequence[i] = 0
        sequence[i + 1] = 0
        return sequence, i + 2

    def _configureDMA(self, sequence, count):
        """Configure DMA for `count` words of `sequence` without triggering.

        `count` must include the sentinel and must not run into a stale tail
        left by a shorter profile in a reused buffer. The previous live buffer
        becomes the spare, so the next build does not clobber this transfer.
        """
        if self._sequence is not sequence:
            self._seqSpare = self._sequence
        self._sequence = sequence  # keep alive for DMA
        ctrl = self._dma.pack_ctrl(
            size=2,  # word transfers
            inc_read=True,
            inc_write=False,
            treq_sel=_PIO0_TX_DREQ[self._smNum],
        )
        self._dma.config(
            read=sequence,
            write=_PIO0_TXF_ADDR[self._smNum],
            count=count,
            ctrl=ctrl,
            trigger=False,
        )

    def _triggerDMA(self):
        """Fire a previously configured DMA channel."""
        self._dma.active(True)

    def _startDMA(self, sequence, count):
        """Configure and immediately trigger DMA for the given sequence array."""
        self._configureDMA(sequence, count)
        self._triggerDMA()

    def _endSegment(self):
        """End the in-flight segment after the current half-period.

        Clears this SM's IRQ flag first. The new segment's irq() waits if
        that flag is still set, and the wait is added to one step period.
        """
        machine.mem32[_PIO0_IRQ] = 1 << self._smNum
        machine.mem32[_SM0_INSTR + self._smNum * _SM_STRIDE] = _MOV_Y_NULL

    @micropython.native
    def _armSegment(self):
        """Queue the new DMA words, then cancel the segment.

        The next pull is at the end of this half-period. At 4800 Hz that is
        at most 104 us away, so the FIFO has to be primed before the cancel
        or the pull blocks and one step period stretches.
        """
        self._dma.active(True)
        self._endSegment()

    @micropython.native
    def _waitStepEdge(self):
        """Spin until the step pin changes.

        Returns at the start of a half-period. A stuck pin falls through.
        """
        pin = self._pin
        level = pin()
        n = 0
        while n < 200000:
            if pin() != level:
                return
            n += 1

    def _commitSequence(self, sequence, count, before_trigger=None, adjust=None):
        """Swap to a prebuilt sequence. Register writes only.

        The current segment runs until this half-period ends. Stale words
        already in the TX FIFO are dropped, and the new buffer is queued
        before the segment is cancelled so the next pull does not block.
        `adjust(sequence, count)`, if given, runs after DMA is programmed and
        before the segment is cancelled so it can patch the pulse count from
        a just-read position. `before_trigger` runs once a half-period has
        just started and the segment is cancelled, before the next rising
        edge (direction changes belong here).
        """
        self._dma.active(False)
        self._configureDMA(sequence, count)
        if adjust is not None:
            count = adjust(sequence, count)
            if not count:
                self.stop()
                return
            trans = _DMA_BASE + self._dma.channel * _DMA_STRIDE + _DMA_TRANS_COUNT
            machine.mem32[trans] = count
        self._clearFifos()
        if before_trigger is None:
            self._armSegment()
            return
        # A direction change has to land before the next rising edge. That
        # edge follows the end of this half-period by a few PIO cycles, so
        # catch the edge that opens the half-period first.
        self._triggerDMA()
        self._waitStepEdge()
        self._endSegment()
        before_trigger()

    def _dropSegment(self, sequence, count, index):
        """Remove the 2-word segment at `index` and rewrite the sentinel."""
        src = index + 2
        while src < count:
            sequence[src - 2] = sequence[src]
            src += 1
        count -= 2
        sequence[count - 2] = 0
        sequence[count - 1] = 0
        return count

    def _scanSequence(self, sequence, count):
        """Return (built pulses, index of longest segment, that segment's pulses)."""
        data_end = count - 2
        built = 0
        best_i = 0
        best_n = -1
        i = 0
        while i < data_end:
            n = sequence[i + 1] + 1
            built += n
            if n > best_n:
                best_n = n
                best_i = i
            i += 2
        return built, best_i, best_n

    def _applyFit(self, sequence, count, built, best_i, best_n, needed):
        """Set the pulse total to `needed` using a scan from `_scanSequence`.

        The cruise path is one word store. A short profile that cannot absorb
        the trim in its longest segment falls back to dropping tail segments.
        """
        if needed < 1 or best_n < 0:
            return None
        delta = built - needed
        if delta == 0:
            return count
        if delta < 0 or best_n - delta >= 1:
            sequence[best_i + 1] = best_n - delta - 1
            return count
        return self._fitSequence(sequence, count, needed)

    def _fitSequence(self, sequence, count, needed):
        """Make the sequence emit exactly `needed` pulses.

        Prefers shrinking or growing the longest segment so a cruise replan
        keeps its decel ramp. If that segment is too short, pulses are removed
        from the tail instead. Returns the word count to hand to DMA, or None
        when the buffer cannot represent `needed`.
        """
        data_end = count - 2
        if data_end < 2 or needed < 1:
            return None

        built = 0
        best_i = 0
        best_n = -1
        i = 0
        while i < data_end:
            n = sequence[i + 1] + 1
            built += n
            if n > best_n:
                best_n = n
                best_i = i
            i += 2

        delta = built - needed
        if delta == 0:
            return count
        if delta < 0 or best_n - delta >= 1:
            sequence[best_i + 1] = best_n - delta - 1
            return count

        while delta > 0:
            data_end = count - 2
            if data_end < 2:
                return None
            i = data_end - 2
            n = sequence[i + 1] + 1
            floor = 1 if i == 0 else 0
            can = n - floor
            if can <= 0:
                return None
            if can >= delta:
                sequence[i + 1] = n - delta - 1
                return count
            delta -= can
            if floor == 0:
                count = self._dropSegment(sequence, count, i)
            else:
                sequence[i + 1] = floor - 1
                return None
        return count

    @property
    def dma_channel(self):
        """Return the integer DMA channel number (0–11)."""
        return self._dma.channel

    @staticmethod
    def trigger_channels(bitmask):
        """Simultaneously trigger multiple DMA channels.

        bitmask is a bitfield where bit N corresponds to DMA channel N.
        Uses the RP2040/RP2350 DMA_MULTI_CHAN_TRIGGER register (single AHB
        write) for hardware-guaranteed simultaneous start.
        """
        machine.mem32[0x50000430] = bitmask

    def prepare(self, points):
        """Configure DMA for the given points without triggering.

        Stops any prior DMA and programs the new sequence so that a subsequent
        call to _triggerDMA() (or trigger_channels()) will start it instantly.
        For multi-axis use: call prepare() on each axis, then fire all channels
        simultaneously via trigger_channels(bitmask).

        points contains n tuples (freq, nbPulses) values.
        """
        sequence, count = self._buildSequence(points)
        self._dma.active(False)  # stop any prior DMA
        self._configureDMA(sequence, count)

    def start(self, points):
        """

        points contains n tuples (freq, nbPulses) values.
        """
        sequence, count = self._buildSequence(points)
        self._dma.active(False)  # stop any prior DMA
        self._startDMA(sequence, count)

    def update(self, points):
        """Replace the remaining motion profile without stopping the motor.

        Non-blocking. Aborts the current DMA transfer and immediately starts a
        new one from the rebuilt sequence. Any data already in the PIO TX FIFO
        (at most 2 old segments) drains naturally before the new DMA data takes
        over, giving a seamless transition at the current speed.

        NOTE: only effective between PIO segments. If the current segment has
        many pulses remaining (e.g. a long cruise), the new profile will not
        start until that segment finishes. Use interrupt_with() when the new
        profile must start within one half-period.

        points contains n tuples (freq, nbPulses) values.
        """
        sequence, count = self._buildSequence(points)
        self._dma.active(False)
        self._startDMA(sequence, count)

    def interrupt_with(self, points):
        """Interrupt the current segment and immediately start a new profile.

        The new DMA buffer is built before the state machine is touched, then
        the current segment is ended after the current half-period. Stale TX
        FIFO words are dropped so the next pull is the new profile.

        Use this instead of update() when the current segment may be long (e.g.
        a cruise phase) and the new profile must start promptly — for example,
        a smooth stop triggered mid-move.

        points contains n tuples (freq, nbPulses) values.
        """
        sequence, count = self._buildSequence(points)
        self._commitSequence(sequence, count)

    def stop(self):
        """Stop pulse generation immediately.

        Freezes the state machine, clears both FIFOs (using the pico-sdk
        pio_sm_clear_fifos pattern: toggle SHIFTCTRL.FJOIN_RX twice), resets
        the SM program counter, and re-enables so it blocks at instruction 0
        (pull(block).side(0)) with the step pin LOW.

        Total time ~50 us vs ~80 ms for the old sm.exec()-string approach.
        """
        self._dma.active(False)  # 1. Stop DMA feeding FIFO

        self._sm.active(0)  # 2. Freeze SM — no more pulses

        self._clearFifos()  # 3. Clear both FIFOs

        self._sm.restart()  # 4. Reset PC to wrap_target (instr 0)

        self._sm.active(1)  # 5. Re-enable: pull(block).side(0)
        #    → pin LOW, blocks on empty FIFO

        self._pulseLength = 0  # 6. Mark as not moving

    @property
    def dma_count(self):
        """Return the number of DMA transfers currently in progress."""
        return self._dma.count
