#!/usr/bin/env python3
"""
CH554 软件复位进入 USB ISP 下载模式脚本

原理 (对应 usb/main.c EP3_OUT 与 usb/usb_descriptor.h report_desc_HID2):
- 新版 VIA 固件 (Interface 2): HID UsagePage = 0xFF60, Usage = 0x61，32 字节 Raw HID (无 Report ID)
- 旧版自定义固件 (Interface 2): HID UsagePage = 0xFF00, Usage = 0x01，64 字节 Output Report (Report ID = 0x3F)
- 发送 [0xF0, 0x00, ...] (VIA) 或 [0x3F, 0xF0, 0x00, ...] (旧版) 后，CH554 会禁用看门狗并跳转到 0x3800 Bootloader

支持后端:
- Windows: 原生 Win32 HID API (hid.dll / setupapi.dll / kernel32.dll)，零第三方依赖
- macOS:   原生 IOKit HID API (CoreFoundation / IOKit)，零第三方依赖
- Linux/通用: hid (hidapi) 或 pyusb
"""

from __future__ import annotations

import argparse
import ctypes
import struct
import sys
import time
from dataclasses import dataclass
from typing import List, Optional

DEFAULT_VID = 0x0606
DEFAULT_PID = 0x0111
VIA_USAGE_PAGE = 0xFF60
VIA_USAGE = 0x61
VIA_REPORT_LEN = 32
VENDOR_USAGE_PAGE = 0xFF00
VENDOR_USAGE = 0x01
REPORT_ID = 0x3F
CMD_ENTER_ISP = 0xF0
REPORT_LEN = 64

VIA_ISP_PACKET = bytes([CMD_ENTER_ISP, 0x00]) + bytes(VIA_REPORT_LEN - 2)
LEGACY_ISP_PACKET = bytes([REPORT_ID, CMD_ENTER_ISP]) + bytes(REPORT_LEN - 2)


@dataclass
class HidDeviceInfo:
    vid: int
    pid: int
    usage_page: int
    usage: int
    manufacturer: str
    product: str
    path: object
    output_report_len: int = VIA_REPORT_LEN
    interface_number: int = -1

    def is_via_config(self) -> bool:
        return self.usage_page == VIA_USAGE_PAGE and self.usage == VIA_USAGE

    def is_legacy_config(self) -> bool:
        return self.usage_page == VENDOR_USAGE_PAGE and self.usage == VENDOR_USAGE

    def is_vendor_config(self) -> bool:
        return self.is_via_config() or self.is_legacy_config()

    def build_isp_packet(self, for_win32_or_hidapi: bool = False) -> bytes:
        if self.is_legacy_config():
            return LEGACY_ISP_PACKET
        if for_win32_or_hidapi:
            # 无 Report ID 的 Raw HID 在 Windows WriteFile / hidapi write 中必须前置 0x00
            return b"\x00" + VIA_ISP_PACKET
        return VIA_ISP_PACKET

    def format_line(self) -> str:
        if self.is_via_config():
            tag = " [VIA配置接口]"
        elif self.is_legacy_config():
            tag = " [旧版配置接口]"
        else:
            tag = ""
        name = f"{self.manufacturer} {self.product}".strip() or "(未知设备)"
        return (
            f"VID=0x{self.vid:04X} PID=0x{self.pid:04X} "
            f"UsagePage=0x{self.usage_page:04X} Usage=0x{self.usage:04X} "
            f"- {name}{tag}"
        )


def parse_hex_or_int(value: str) -> int:
    return int(value, 0)


# ---------------------------------------------------------------------------
# Windows 原生 Win32 HID 后端 (零第三方依赖)
# ---------------------------------------------------------------------------

class _WinGuid(ctypes.Structure):
    _fields_ = [
        ("Data1", ctypes.c_uint32),
        ("Data2", ctypes.c_uint16),
        ("Data3", ctypes.c_uint16),
        ("Data4", ctypes.c_ubyte * 8),
    ]


class _WinSpDeviceInterfaceData(ctypes.Structure):
    _fields_ = [
        ("cbSize", ctypes.c_uint32),
        ("InterfaceClassGuid", _WinGuid),
        ("Flags", ctypes.c_uint32),
        ("Reserved", ctypes.c_size_t),
    ]


class _WinHiddAttributes(ctypes.Structure):
    _fields_ = [
        ("Size", ctypes.c_uint32),
        ("VendorID", ctypes.c_uint16),
        ("ProductID", ctypes.c_uint16),
        ("VersionNumber", ctypes.c_uint16),
    ]


class _WinHidpCaps(ctypes.Structure):
    _fields_ = [
        ("Usage", ctypes.c_uint16),
        ("UsagePage", ctypes.c_uint16),
        ("InputReportByteLength", ctypes.c_uint16),
        ("OutputReportByteLength", ctypes.c_uint16),
        ("FeatureReportByteLength", ctypes.c_uint16),
        ("Reserved", ctypes.c_uint16 * 17),
        ("NumberLinkCollectionNodes", ctypes.c_uint16),
        ("NumberInputButtonCaps", ctypes.c_uint16),
        ("NumberInputValueCaps", ctypes.c_uint16),
        ("NumberInputDataIndices", ctypes.c_uint16),
        ("NumberOutputButtonCaps", ctypes.c_uint16),
        ("NumberOutputValueCaps", ctypes.c_uint16),
        ("NumberOutputDataIndices", ctypes.c_uint16),
        ("NumberFeatureButtonCaps", ctypes.c_uint16),
        ("NumberFeatureValueCaps", ctypes.c_uint16),
        ("NumberFeatureDataIndices", ctypes.c_uint16),
    ]


def _win32_detail_cb_size() -> int:
    return 8 if ctypes.sizeof(ctypes.c_void_p) == 8 else 6


def _win32_load_dlls():
    hid = ctypes.WinDLL("hid", use_last_error=True)
    setupapi = ctypes.WinDLL("setupapi", use_last_error=True)
    kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)

    hid.HidD_GetHidGuid.argtypes = [ctypes.POINTER(_WinGuid)]
    hid.HidD_GetHidGuid.restype = None

    hid.HidD_GetAttributes.argtypes = [ctypes.c_void_p, ctypes.POINTER(_WinHiddAttributes)]
    hid.HidD_GetAttributes.restype = ctypes.c_uint8

    hid.HidD_GetPreparsedData.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_void_p)]
    hid.HidD_GetPreparsedData.restype = ctypes.c_uint8

    hid.HidD_FreePreparsedData.argtypes = [ctypes.c_void_p]
    hid.HidD_FreePreparsedData.restype = ctypes.c_uint8

    hid.HidP_GetCaps.argtypes = [ctypes.c_void_p, ctypes.POINTER(_WinHidpCaps)]
    hid.HidP_GetCaps.restype = ctypes.c_int32

    hid.HidD_GetManufacturerString.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_uint32]
    hid.HidD_GetManufacturerString.restype = ctypes.c_uint8

    hid.HidD_GetProductString.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_uint32]
    hid.HidD_GetProductString.restype = ctypes.c_uint8

    setupapi.SetupDiGetClassDevsW.argtypes = [
        ctypes.POINTER(_WinGuid),
        ctypes.c_wchar_p,
        ctypes.c_void_p,
        ctypes.c_uint32,
    ]
    setupapi.SetupDiGetClassDevsW.restype = ctypes.c_void_p

    setupapi.SetupDiEnumDeviceInterfaces.argtypes = [
        ctypes.c_void_p,
        ctypes.c_void_p,
        ctypes.POINTER(_WinGuid),
        ctypes.c_uint32,
        ctypes.POINTER(_WinSpDeviceInterfaceData),
    ]
    setupapi.SetupDiEnumDeviceInterfaces.restype = ctypes.c_int32

    setupapi.SetupDiGetDeviceInterfaceDetailW.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(_WinSpDeviceInterfaceData),
        ctypes.c_void_p,
        ctypes.c_uint32,
        ctypes.POINTER(ctypes.c_uint32),
        ctypes.c_void_p,
    ]
    setupapi.SetupDiGetDeviceInterfaceDetailW.restype = ctypes.c_int32

    setupapi.SetupDiDestroyDeviceInfoList.argtypes = [ctypes.c_void_p]
    setupapi.SetupDiDestroyDeviceInfoList.restype = ctypes.c_int32

    kernel32.CreateFileW.argtypes = [
        ctypes.c_wchar_p,
        ctypes.c_uint32,
        ctypes.c_uint32,
        ctypes.c_void_p,
        ctypes.c_uint32,
        ctypes.c_uint32,
        ctypes.c_void_p,
    ]
    kernel32.CreateFileW.restype = ctypes.c_void_p

    kernel32.WriteFile.argtypes = [
        ctypes.c_void_p,
        ctypes.c_void_p,
        ctypes.c_uint32,
        ctypes.POINTER(ctypes.c_uint32),
        ctypes.c_void_p,
    ]
    kernel32.WriteFile.restype = ctypes.c_int32

    kernel32.CloseHandle.argtypes = [ctypes.c_void_p]
    kernel32.CloseHandle.restype = ctypes.c_int32

    return hid, setupapi, kernel32


def _win32_read_wchar_string(fn, handle) -> str:
    buf = ctypes.create_unicode_buffer(256)
    if fn(handle, buf, ctypes.sizeof(buf)):
        return buf.value.strip()
    return ""


def _win32_enumerate() -> List[HidDeviceInfo]:
    hid, setupapi, kernel32 = _win32_load_dlls()

    invalid_handle = ctypes.c_void_p(-1).value
    digcf_present = 0x00000002
    digcf_deviceinterface = 0x00000010
    file_share_rw = 0x00000001 | 0x00000002
    open_existing = 3
    hidp_status_success = 0x00110000

    guid = _WinGuid()
    hid.HidD_GetHidGuid(ctypes.byref(guid))

    dev_info = setupapi.SetupDiGetClassDevsW(
        ctypes.byref(guid), None, None, digcf_present | digcf_deviceinterface
    )
    if dev_info is None or dev_info == invalid_handle:
        raise OSError(f"SetupDiGetClassDevsW 失败, err={ctypes.get_last_error()}")

    results: List[HidDeviceInfo] = []
    try:
        idx = 0
        while True:
            iface_data = _WinSpDeviceInterfaceData()
            iface_data.cbSize = ctypes.sizeof(_WinSpDeviceInterfaceData)
            if not setupapi.SetupDiEnumDeviceInterfaces(
                dev_info, None, ctypes.byref(guid), idx, ctypes.byref(iface_data)
            ):
                break
            idx += 1

            req_size = ctypes.c_uint32(0)
            setupapi.SetupDiGetDeviceInterfaceDetailW(
                dev_info, ctypes.byref(iface_data), None, 0, ctypes.byref(req_size), None
            )
            if req_size.value < 6:
                continue

            detail_buf = ctypes.create_string_buffer(req_size.value)
            struct.pack_into("<I", detail_buf, 0, _win32_detail_cb_size())
            if not setupapi.SetupDiGetDeviceInterfaceDetailW(
                dev_info,
                ctypes.byref(iface_data),
                detail_buf,
                req_size.value,
                None,
                None,
            ):
                continue

            device_path = detail_buf.raw[4:].decode("utf-16-le", errors="ignore").split("\x00", 1)[0]
            if not device_path:
                continue

            handle = kernel32.CreateFileW(
                device_path, 0, file_share_rw, None, open_existing, 0, None
            )
            if handle is None or handle == invalid_handle:
                continue

            try:
                attrs = _WinHiddAttributes()
                attrs.Size = ctypes.sizeof(_WinHiddAttributes)
                if not hid.HidD_GetAttributes(handle, ctypes.byref(attrs)):
                    continue

                usage_page = 0
                usage = 0
                out_len = 0
                preparsed = ctypes.c_void_p()
                if hid.HidD_GetPreparsedData(handle, ctypes.byref(preparsed)):
                    try:
                        caps = _WinHidpCaps()
                        if hid.HidP_GetCaps(preparsed, ctypes.byref(caps)) == hidp_status_success:
                            usage_page = caps.UsagePage
                            usage = caps.Usage
                            out_len = caps.OutputReportByteLength
                    finally:
                        hid.HidD_FreePreparsedData(preparsed)

                if out_len <= 0:
                    out_len = (
                        REPORT_LEN
                        if usage_page == VENDOR_USAGE_PAGE
                        else (VIA_REPORT_LEN + 1)
                    )

                manufacturer = _win32_read_wchar_string(hid.HidD_GetManufacturerString, handle)
                product = _win32_read_wchar_string(hid.HidD_GetProductString, handle)

                results.append(
                    HidDeviceInfo(
                        vid=attrs.VendorID,
                        pid=attrs.ProductID,
                        usage_page=usage_page,
                        usage=usage,
                        manufacturer=manufacturer,
                        product=product,
                        path=device_path,
                        output_report_len=out_len,
                    )
                )
            finally:
                kernel32.CloseHandle(handle)
    finally:
        setupapi.SetupDiDestroyDeviceInfoList(dev_info)

    return results


def _win32_send_reset(dev: HidDeviceInfo) -> None:
    _, _, kernel32 = _win32_load_dlls()

    invalid_handle = ctypes.c_void_p(-1).value
    generic_rw = 0x80000000 | 0x40000000
    file_share_rw = 0x00000001 | 0x00000002
    open_existing = 3

    handle = kernel32.CreateFileW(
        str(dev.path), generic_rw, file_share_rw, None, open_existing, 0, None
    )
    if handle is None or handle == invalid_handle:
        err = ctypes.get_last_error()
        raise OSError(f"无法打开 HID 设备进行写入 (Win32 error={err}): {dev.path}")

    try:
        packet = dev.build_isp_packet(for_win32_or_hidapi=True)
        write_len = max(dev.output_report_len, len(packet))
        payload = packet + bytes(write_len - len(packet))
        buf = ctypes.create_string_buffer(payload, write_len)
        written = ctypes.c_uint32(0)

        ok = kernel32.WriteFile(handle, buf, write_len, ctypes.byref(written), None)
        if not ok:
            err = ctypes.get_last_error()
            # CH554 收到 0xF0 后 10ms 内断 USB 跳入 0x3800，部分主机会返回断连错误
            if err not in (31, 995, 1167):
                raise OSError(f"WriteFile 发送失败 (Win32 error={err})")
    finally:
        kernel32.CloseHandle(handle)


# ---------------------------------------------------------------------------
# macOS 原生 IOKit 后端 (零第三方依赖)
# ---------------------------------------------------------------------------

def _iokit_load():
    cf = ctypes.CDLL("/System/Library/Frameworks/CoreFoundation.framework/CoreFoundation")
    iokit = ctypes.CDLL("/System/Library/Frameworks/IOKit.framework/IOKit")

    cf.CFStringCreateWithCString.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_uint32]
    cf.CFStringCreateWithCString.restype = ctypes.c_void_p

    cf.CFStringGetCString.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_long, ctypes.c_uint32]
    cf.CFStringGetCString.restype = ctypes.c_bool

    cf.CFNumberGetValue.argtypes = [ctypes.c_void_p, ctypes.c_long, ctypes.c_void_p]
    cf.CFNumberGetValue.restype = ctypes.c_bool

    cf.CFGetTypeID.argtypes = [ctypes.c_void_p]
    cf.CFGetTypeID.restype = ctypes.c_ulong
    cf.CFStringGetTypeID.restype = ctypes.c_ulong
    cf.CFNumberGetTypeID.restype = ctypes.c_ulong

    cf.CFSetGetCount.argtypes = [ctypes.c_void_p]
    cf.CFSetGetCount.restype = ctypes.c_long
    cf.CFSetGetValues.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_void_p)]
    cf.CFSetGetValues.restype = None

    cf.CFRelease.argtypes = [ctypes.c_void_p]
    cf.CFRelease.restype = None

    iokit.IOHIDManagerCreate.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
    iokit.IOHIDManagerCreate.restype = ctypes.c_void_p
    iokit.IOHIDManagerSetDeviceMatching.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
    iokit.IOHIDManagerSetDeviceMatching.restype = None
    iokit.IOHIDManagerOpen.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
    iokit.IOHIDManagerOpen.restype = ctypes.c_int32
    iokit.IOHIDManagerClose.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
    iokit.IOHIDManagerClose.restype = ctypes.c_int32
    iokit.IOHIDManagerCopyDevices.argtypes = [ctypes.c_void_p]
    iokit.IOHIDManagerCopyDevices.restype = ctypes.c_void_p

    iokit.IOHIDDeviceGetProperty.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
    iokit.IOHIDDeviceGetProperty.restype = ctypes.c_void_p
    iokit.IOHIDDeviceOpen.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
    iokit.IOHIDDeviceOpen.restype = ctypes.c_int32
    iokit.IOHIDDeviceClose.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
    iokit.IOHIDDeviceClose.restype = ctypes.c_int32
    iokit.IOHIDDeviceSetReport.argtypes = [
        ctypes.c_void_p,
        ctypes.c_uint32,
        ctypes.c_long,
        ctypes.c_void_p,
        ctypes.c_long,
    ]
    iokit.IOHIDDeviceSetReport.restype = ctypes.c_int32

    return cf, iokit


def _iokit_prop_int(cf, iokit, dev, key: bytes) -> int:
    cf_key = cf.CFStringCreateWithCString(None, key, 0x08000100)
    try:
        ref = iokit.IOHIDDeviceGetProperty(dev, cf_key)
        if ref and cf.CFGetTypeID(ref) == cf.CFNumberGetTypeID():
            val = ctypes.c_int32(0)
            if cf.CFNumberGetValue(ref, 3, ctypes.byref(val)):  # kCFNumberSInt32Type = 3
                return val.value
        return 0
    finally:
        if cf_key:
            cf.CFRelease(cf_key)


def _iokit_prop_str(cf, iokit, dev, key: bytes) -> str:
    cf_key = cf.CFStringCreateWithCString(None, key, 0x08000100)
    try:
        ref = iokit.IOHIDDeviceGetProperty(dev, cf_key)
        if ref and cf.CFGetTypeID(ref) == cf.CFStringGetTypeID():
            buf = ctypes.create_string_buffer(256)
            if cf.CFStringGetCString(ref, buf, ctypes.sizeof(buf), 0x08000100):
                return buf.value.decode("utf-8", errors="replace").strip()
        return ""
    finally:
        if cf_key:
            cf.CFRelease(cf_key)


def _iokit_enumerate() -> List[HidDeviceInfo]:
    cf, iokit = _iokit_load()
    mgr = iokit.IOHIDManagerCreate(None, 0)
    if not mgr:
        raise RuntimeError("IOHIDManagerCreate 失败")

    results: List[HidDeviceInfo] = []
    try:
        iokit.IOHIDManagerSetDeviceMatching(mgr, None)
        iokit.IOHIDManagerOpen(mgr, 0)
        dev_set = iokit.IOHIDManagerCopyDevices(mgr)
        if not dev_set:
            return results
        try:
            count = cf.CFSetGetCount(dev_set)
            if count <= 0:
                return results
            arr = (ctypes.c_void_p * count)()
            cf.CFSetGetValues(dev_set, arr)
            for i in range(count):
                dev = arr[i]
                vid = _iokit_prop_int(cf, iokit, dev, b"VendorID")
                pid = _iokit_prop_int(cf, iokit, dev, b"ProductID")
                usage_page = _iokit_prop_int(cf, iokit, dev, b"PrimaryUsagePage")
                usage = _iokit_prop_int(cf, iokit, dev, b"PrimaryUsage")
                location = _iokit_prop_int(cf, iokit, dev, b"LocationID")
                manufacturer = _iokit_prop_str(cf, iokit, dev, b"Manufacturer")
                product = _iokit_prop_str(cf, iokit, dev, b"Product")
                results.append(
                    HidDeviceInfo(
                        vid=vid,
                        pid=pid,
                        usage_page=usage_page,
                        usage=usage,
                        manufacturer=manufacturer,
                        product=product,
                        path=(vid, pid, usage_page, usage, location),
                    )
                )
        finally:
            cf.CFRelease(dev_set)
    finally:
        iokit.IOHIDManagerClose(mgr, 0)
        cf.CFRelease(mgr)

    return results


def _iokit_send_reset(target: HidDeviceInfo) -> None:
    cf, iokit = _iokit_load()
    mgr = iokit.IOHIDManagerCreate(None, 0)
    if not mgr:
        raise RuntimeError("IOHIDManagerCreate 失败")

    try:
        iokit.IOHIDManagerSetDeviceMatching(mgr, None)
        iokit.IOHIDManagerOpen(mgr, 0)
        dev_set = iokit.IOHIDManagerCopyDevices(mgr)
        if not dev_set:
            raise RuntimeError("未枚举到任何 HID 设备")
        try:
            count = cf.CFSetGetCount(dev_set)
            arr = (ctypes.c_void_p * count)()
            cf.CFSetGetValues(dev_set, arr)
            for i in range(count):
                dev = arr[i]
                ident = (
                    _iokit_prop_int(cf, iokit, dev, b"VendorID"),
                    _iokit_prop_int(cf, iokit, dev, b"ProductID"),
                    _iokit_prop_int(cf, iokit, dev, b"PrimaryUsagePage"),
                    _iokit_prop_int(cf, iokit, dev, b"PrimaryUsage"),
                    _iokit_prop_int(cf, iokit, dev, b"LocationID"),
                )
                if ident != target.path:
                    continue

                rc = iokit.IOHIDDeviceOpen(dev, 0)
                if rc != 0:
                    raise OSError(f"IOHIDDeviceOpen 失败 (IOReturn=0x{rc & 0xFFFFFFFF:08X})")
                try:
                    packet = target.build_isp_packet(for_win32_or_hidapi=False)
                    report_id = REPORT_ID if target.is_legacy_config() else 0
                    buf = ctypes.create_string_buffer(packet, len(packet))
                    ret = iokit.IOHIDDeviceSetReport(
                        dev, 1, report_id, buf, len(packet)  # kIOHIDReportTypeOutput = 1
                    )
                    # CH554 立即断线进入 0x3800 时，macOS 可能返回 kIOReturnAborted / kIOReturnNotAttached
                    if ret not in (0, -536870165, -536870212, -536870184):
                        raise OSError(f"IOHIDDeviceSetReport 失败 (IOReturn=0x{ret & 0xFFFFFFFF:08X})")
                    return
                finally:
                    iokit.IOHIDDeviceClose(dev, 0)
            raise RuntimeError("目标 HID 设备已断开")
        finally:
            cf.CFRelease(dev_set)
    finally:
        iokit.IOHIDManagerClose(mgr, 0)
        cf.CFRelease(mgr)


# ---------------------------------------------------------------------------
# 第三方可选后端: hid (hidapi) 与 pyusb
# ---------------------------------------------------------------------------

def _hidapi_enumerate() -> List[HidDeviceInfo]:
    import hid  # type: ignore

    results: List[HidDeviceInfo] = []
    for item in hid.enumerate():
        results.append(
            HidDeviceInfo(
                vid=item.get("vendor_id", 0),
                pid=item.get("product_id", 0),
                usage_page=item.get("usage_page", 0),
                usage=item.get("usage", 0),
                manufacturer=item.get("manufacturer_string") or "",
                product=item.get("product_string") or "",
                path=item.get("path"),
                interface_number=item.get("interface_number", -1),
            )
        )
    return results


def _hidapi_send_reset(dev: HidDeviceInfo) -> None:
    import hid  # type: ignore

    packet = dev.build_isp_packet(for_win32_or_hidapi=True)
    if hasattr(hid, "Device"):
        with hid.Device(path=dev.path) as hdev:
            hdev.write(packet)
    else:
        hdev = hid.device()
        hdev.open_path(dev.path)
        try:
            hdev.write(packet)
        finally:
            hdev.close()


def _pyusb_enumerate() -> List[HidDeviceInfo]:
    import usb.core  # type: ignore

    results: List[HidDeviceInfo] = []
    for dev in usb.core.find(find_all=True) or []:
        try:
            mfg = dev.manufacturer or ""
            prod = dev.product or ""
        except Exception:
            mfg = ""
            prod = ""
        usage_page = VIA_USAGE_PAGE
        usage = VIA_USAGE
        out_len = VIA_REPORT_LEN
        try:
            cfg = dev.get_active_configuration()
            intf = cfg[(2, 0)]
            for ep in intf:
                if ep.bEndpointAddress == 0x03 and ep.wMaxPacketSize >= 64:
                    usage_page = VENDOR_USAGE_PAGE
                    usage = VENDOR_USAGE
                    out_len = REPORT_LEN
                    break
        except Exception:
            pass
        results.append(
            HidDeviceInfo(
                vid=dev.idVendor,
                pid=dev.idProduct,
                usage_page=usage_page,
                usage=usage,
                manufacturer=mfg,
                product=prod,
                path=(dev.bus, dev.address),
                output_report_len=out_len,
                interface_number=2,
            )
        )
    return results


def _pyusb_send_reset(target: HidDeviceInfo) -> None:
    import usb.core  # type: ignore

    dev = usb.core.find(idVendor=target.vid, idProduct=target.pid)
    if dev is None:
        raise RuntimeError("未找到目标 USB 设备")

    intf = 2
    detached = False
    try:
        if sys.platform.startswith("linux") and dev.is_kernel_driver_active(intf):
            dev.detach_kernel_driver(intf)
            detached = True
    except Exception:
        pass

    packet = target.build_isp_packet(for_win32_or_hidapi=False)
    try:
        dev.write(0x03, packet, timeout=1000)
    except usb.core.USBError:
        # CH554 收到指令后立刻断开跳转 ISP，可能引发超时/断连错误
        pass
    finally:
        if detached:
            try:
                dev.attach_kernel_driver(intf)
            except Exception:
                pass


# ---------------------------------------------------------------------------
# 后端调度与命令行入口
# ---------------------------------------------------------------------------

def resolve_backend(choice: str) -> str:
    if choice != "auto":
        return choice
    if sys.platform == "win32":
        return "win32"
    if sys.platform == "darwin":
        return "iokit"
    try:
        import hid  # noqa: F401
        return "hid"
    except ImportError:
        return "pyusb"


def enumerate_devices(backend: str) -> List[HidDeviceInfo]:
    if backend == "win32":
        return _win32_enumerate()
    if backend == "iokit":
        return _iokit_enumerate()
    if backend == "hid":
        return _hidapi_enumerate()
    if backend == "pyusb":
        return _pyusb_enumerate()
    raise ValueError(f"未知后端: {backend}")


def send_reset(backend: str, dev: HidDeviceInfo) -> None:
    if backend == "win32":
        _win32_send_reset(dev)
    elif backend == "iokit":
        _iokit_send_reset(dev)
    elif backend == "hid":
        _hidapi_send_reset(dev)
    elif backend == "pyusb":
        _pyusb_send_reset(dev)
    else:
        raise ValueError(f"未知后端: {backend}")


def select_target(
    devices: List[HidDeviceInfo], vid: int, pid: int, match_any: bool
) -> Optional[HidDeviceInfo]:
    if match_any:
        candidates = [d for d in devices if d.is_vendor_config()]
        if len(candidates) == 1:
            return candidates[0]
        if len(candidates) > 1:
            print("检测到多个配置接口 (UsagePage=0xFF60/0xFF00) 设备，请使用 --vid / --pid 指定:", file=sys.stderr)
            for item in candidates:
                print(f"  {item.format_line()}", file=sys.stderr)
            return None
        return None

    exact = [d for d in devices if d.vid == vid and d.pid == pid and d.is_vendor_config()]
    if exact:
        exact.sort(key=lambda d: 0 if d.is_via_config() else 1)
        return exact[0]

    # 部分后端 (如 pyusb) 无法读取 HID UsagePage，仅按 VID/PID 兜底
    by_id = [d for d in devices if d.vid == vid and d.pid == pid and d.interface_number in (-1, 2)]
    return by_id[0] if by_id else None


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="向 CH554 发送软件复位命令 (兼容 VIA 0xFF60 与旧版 0xFF00)，进入 USB ISP 下载模式"
    )
    parser.add_argument("-l", "--list", action="store_true", help="列出当前系统的 HID 设备")
    parser.add_argument(
        "--vid",
        type=parse_hex_or_int,
        default=DEFAULT_VID,
        help=f"目标设备 VID (默认 0x{DEFAULT_VID:04X})",
    )
    parser.add_argument(
        "--pid",
        type=parse_hex_or_int,
        default=DEFAULT_PID,
        help=f"目标设备 PID (默认 0x{DEFAULT_PID:04X})",
    )
    parser.add_argument(
        "--any",
        action="store_true",
        help="不限 VID/PID，自动匹配唯一一个 VIA (0xFF60) 或旧版 (0xFF00) 配置接口设备",
    )
    parser.add_argument(
        "--backend",
        choices=["auto", "win32", "iokit", "hid", "pyusb"],
        default="auto",
        help="选择通信后端 (默认 auto，在 Windows 上使用原生 Win32 HID)",
    )
    args = parser.parse_args(argv)

    backend = resolve_backend(args.backend)
    try:
        devices = enumerate_devices(backend)
    except Exception as exc:
        print(f"枚举 HID 设备失败 (backend={backend}): {exc}", file=sys.stderr)
        return 1

    if args.list:
        if not devices:
            print("未检测到任何 HID 设备。")
            return 0
        print(f"当前后端: {backend}，共检测到 {len(devices)} 个 HID 接口:")
        for item in devices:
            print(f"  {item.format_line()}")
        return 0

    target = select_target(devices, args.vid, args.pid, args.any)
    if target is None:
        print(
            f"未找到目标设备 (backend={backend}, VID=0x{args.vid:04X}, PID=0x{args.pid:04X}, UsagePage=0xFF60/0xFF00)。",
            file=sys.stderr,
        )
        vendor_devs = [d for d in devices if d.is_vendor_config()]
        if vendor_devs:
            print("检测到以下其他配置接口设备 (可加 --any 或指定 --vid/--pid):", file=sys.stderr)
            for item in vendor_devs:
                print(f"  {item.format_line()}", file=sys.stderr)
        else:
            print("提示: 请确认键盘已通过 USB 线直连电脑；可运行 --list 查看设备列表。", file=sys.stderr)
        return 1

    print(f"正在向设备发送进入 ISP 复位指令 ({backend}):")
    print(f"  {target.format_line()}")
    try:
        send_reset(backend, target)
    except Exception as exc:
        print(f"发送复位指令失败: {exc}", file=sys.stderr)
        return 1

    time.sleep(0.8)
    print("复位指令已发送！CH554 应已进入 USB ISP 模式 (VID=0x4348, PID=0x55E0)。")
    print("现在可在 WCHISPTool / wchisp 中直接下载新的 ch554.bin。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
