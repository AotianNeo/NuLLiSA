DefinitionBlock ("", "SSDT", 2, "CHIMER", "POWER", 1)
{
    Name (CSTP, Package () {
        2,
        Package () { ResourceTemplate () { Register (FFixedHW, 0, 0, 0) }, 1, 1, 1000 },
        Package () { ResourceTemplate () { Register (FFixedHW, 1, 2, 0x10, 3) }, 2, 10, 500 }
    })
    Scope (\_SB) {
        OperationRegion (CPWR, SystemIO, 0x630, 0x20)
        Field (CPWR, ByteAcc, NoLock, Preserve) {
            PRES, 8, ACIN, 8, BSTA, 8, Offset (4),
            AccessAs (DWordAcc, 0),
            RATE, 32, REMN, 32, VOLT, 32, DCAP, 32, FULL, 32, DVLT, 32
        }
        Device (PWRB) {
            Name (_HID, EisaId ("PNP0C0C"))
            Name (_PRW, Package () { 2, 3 })
        }
        Device (SLPB) {
            Name (_HID, EisaId ("PNP0C0E"))
            Name (_PRW, Package () { 1, 3 })
        }
        Device (ADP1) {
            Name (_HID, "ACPI0003")
            Name (_STA, 0x0F)
            Method (_PSR) { Return (ACIN) }
        }
        Device (BAT0) {
            Name (_HID, EisaId ("PNP0C0A"))
            Method (_STA) {
                If (And (PRES, 2)) { Return (0x1F) }
                Return (Zero)
            }
            Method (_BIF, 0, Serialized) {
                Local0 = Package (13) { Zero, Zero, Zero, One, Zero, Zero, Zero,
                    One, One, "Chimera", "0001", "LION", "ChimeraVM" }
                Local0[1] = DCAP
                Local0[2] = FULL
                Local0[4] = DVLT
                Local0[5] = FULL / 10
                Local0[6] = FULL / 20
                Return (Local0)
            }
            Method (_BST, 0, Serialized) {
                Local0 = Package (4) { Zero, Zero, Zero, Zero }
                Local0[0] = BSTA
                Local0[1] = RATE
                Local0[2] = REMN
                Local0[3] = VOLT
                Return (Local0)
            }
        }
    }
    Scope (\_GPE) {
        Method (_L00) {
            Notify (\_SB.ADP1, 0x80)
            Notify (\_SB.BAT0, 0x80)
        }
        Method (_L01) { Notify (\_SB.SLPB, 0x80) }
        Method (_L02) { Notify (\_SB.PWRB, 0x80) }
    }
}
