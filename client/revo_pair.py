"""Read-only discovery for the paired G1 FTDI adapter. Included in SSH payload."""
from contextlib import ExitStack

PAIRED = {
    'left': (126, 2, b'BCXTL2118J2600013'),
    'right': (127, 1, b'BCXTR2118J2600003'),
}

def verify(handle, side):
    address, sku, serial = PAIRED[side]
    data = info(handle, address)
    if not data:
        return False
    try:
        v = data.contents
        check((v.sku, v.hw, v.sn, v.fw) == (sku, 6, serial, b'1.0.22.U'),
              '手部序列号、型号或固件不匹配')
    finally:
        free(data)
    check(mode(handle, address) == 0, '单位模式不符')
    return True

def discover(stack, sides=('left','right')):
    found = {}
    for interface in (3,2,0,1):
        if len(found)==len(sides):
            break
        link='/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTC0RA9T-if%02d-port0'%interface
        port=os.path.realpath(link)
        if not port.startswith('/dev/ttyUSB') or not os.path.exists(port):
            continue
        if subprocess.run(['fuser',port],stderr=subprocess.DEVNULL).returncode!=1:
            continue
        handle=op(port.encode(),460800)
        if not handle:
            continue
        stack.callback(close,handle)
        for side in sides:
            if side not in found and verify(handle,side):
                found[side]=(handle,PAIRED[side][0],os.path.basename(port))
    check(found,'未找到已配对的灵巧手，请检查串口占用和接线')
    return found
