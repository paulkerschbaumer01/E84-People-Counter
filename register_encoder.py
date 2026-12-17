import re

RAW_REGISTERS = """
MAIN 0x0000 0x001e8270
ADC0 0x0001 0x000a0210
PACR1 0x0004 0x00e967fd
PACR2 0x0005 0x000805b4
SFCTL 0x0006 0x001027ff
SADC_CTRL 0x0007 0x00010700
CSP_I_0 0x0008 0x00000000
CSP_I_1 0x0009 0x00000000
CSP_I_2 0x000a 0x00000000
CSCI 0x000b 0x00000be0
CSP_D_0 0x000c 0x00000000
CSP_D_1 0x000d 0x00000000
CSP_D_2 0x000e 0x00000000
CSCDS 0x000f 0x00000b60
CS1_U_0 0x0010 0x0013cc51
CS1_U_1 0x0011 0x006ff41f
CS1_U_2 0x0012 0x00000000
CS1 0x0016 0x00000490
CS2 0x001d 0x00000480
CS3 0x0024 0x00000480
CS4 0x002b 0x00000480
CCR0 0x002c 0x0011be0e
CCR1 0x002d 0x0045840a
CCR2 0x002e 0x0001f000
CCR3 0x002f 0x00787e1e
PLL1_0 0x0030 0x00e71a94
PLL1_1 0x0031 0x00000262
PLL1_2 0x0032 0x000002b2
PLL1_3 0x0033 0x00000080
PLL1_4 0x0034 0x00000000
PLL1_5 0x0035 0x00000000
PLL1_6 0x0036 0x00000000
PLL1_7 0x0037 0x0035cd10
PLL2_7 0x003f 0x00000100
PLL3_7 0x0047 0x00000100
PLL4_7 0x004f 0x00000100
RFT1 0x0056 0x00000000
SDFT0 0x005b 0x00000000
"""

REGADR_POS = 25
REGADR_MSK = 0xFE000000
WR_OP_MSK = 0x01000000
DATA_POS = 0
DATA_MSK = 0x00FFFFFF


def encode_spi_write(reg_addr: int, data: int) -> int:
    word = (reg_addr << REGADR_POS) & REGADR_MSK
    word |= WR_OP_MSK
    word |= (data << DATA_POS) & DATA_MSK
    return word & 0xFFFFFFFF


def parse_and_generate(raw_text: str, array_name: str = "register_list_p1") -> str:
    entries: list[tuple[str, int, int, int]] = []

    for line in raw_text.strip().splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        match = re.match(r"^(\S+)\s+(0x[0-9a-fA-F]+|\d+)\s+(0x[0-9a-fA-F]+|\d+)$", line)
        if not match:
            raise ValueError(f"Could not parse line: {line!r}")

        name, addr_str, val_str = match.groups()
        reg_addr = int(addr_str, 0)
        data = int(val_str, 0)
        encoded = encode_spi_write(reg_addr, data)
        entries.append((name, reg_addr, data, encoded))

    lines = [f"uint32_t {array_name}[] = {{"]
    for name, reg_addr, _, encoded in entries:
        lines.append(f"    0x{encoded:08x}UL,  /* {name} (0x{reg_addr:02x}) */")
    lines.append("};")
    return "\n".join(lines)


if __name__ == "__main__":
    print(parse_and_generate(RAW_REGISTERS))
