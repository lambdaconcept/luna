#
# This file is part of LUNA.
#
# Copyright (c) 2024 Great Scott Gadgets <info@greatscottgadgets.com>
# SPDX-License-Identifier: BSD-3-Clause
from luna.gateware.test            import usb_domain_test_case
from luna.gateware.test.usb2       import USBDeviceTest

from luna.gateware.usb.usb2        import USBPacketID
from luna.gateware.usb.usb2.device import USBDevice

from usb_protocol.emitters         import DeviceDescriptorCollection
from usb_protocol.types            import DescriptorTypes

class FullDeviceTest(USBDeviceTest):
    """ :meta private: """

    FRAGMENT_UNDER_TEST = USBDevice
    FRAGMENT_ARGUMENTS = {'handle_clocking': False}

    def traces_of_interest(self):
        return (
            self.utmi.tx_data,
            self.utmi.tx_valid,
            self.utmi.rx_data,
            self.utmi.rx_valid,
        )

    def initialize_signals(self):

        # Keep our device from resetting.
        yield self.utmi.line_state.eq(0b01)

        # Have our USB device connected.
        yield self.dut.connect.eq(1)

        # Pretend our PHY is always ready to accept data,
        # so we can move forward quickly.
        yield self.utmi.tx_ready.eq(1)


    def provision_dut(self, dut):
        self.descriptors = descriptors = DeviceDescriptorCollection()

        with descriptors.DeviceDescriptor() as d:
            d.idVendor           = 0x1209
            d.idProduct          = 0x0001

            d.iManufacturer      = "LUNA"
            d.iProduct           = "Test Device"
            d.iSerialNumber      = "1234"

            d.bNumConfigurations = 1

        # Provide a core configuration descriptor for testing.
        with descriptors.ConfigurationDescriptor() as c:

            with c.InterfaceDescriptor() as i:
                i.bInterfaceNumber = 0

                with i.EndpointDescriptor() as e:
                    e.bEndpointAddress = 0x01
                    e.wMaxPacketSize   = 512

                with i.EndpointDescriptor() as e:
                    e.bEndpointAddress = 0x81
                    e.wMaxPacketSize   = 512

        dut.add_standard_control_endpoint(descriptors)


    @usb_domain_test_case
    def test_enumeration(self):

        # Reference enumeration process (quirks merged from Linux, macOS, and Windows):
        # - Read 8 bytes of device descriptor.
        # - Read 64 bytes of device descriptor.
        # - Set address.
        # - Read exact device descriptor length.
        # - Read device qualifier descriptor, three times.
        # - Read config descriptor (without subordinates).
        # - Read language descriptor.
        # - Read Windows extended descriptors. [optional]
        # - Read string descriptors from device descriptor (wIndex=language id).
        # - Set configuration.
        # - Read back configuration number and validate.


        # Read 8 bytes of our device descriptor.
        handshake, data = yield from self.get_descriptor(DescriptorTypes.DEVICE, length=8)
        self.assertEqual(handshake, USBPacketID.ACK)
        self.assertEqual(bytes(data), self.descriptors.get_descriptor_bytes(DescriptorTypes.DEVICE)[0:8])

        # Read 64 bytes of our device descriptor, no matter its length.
        handshake, data = yield from self.get_descriptor(DescriptorTypes.DEVICE, length=64)
        self.assertEqual(handshake, USBPacketID.ACK)
        self.assertEqual(bytes(data), self.descriptors.get_descriptor_bytes(DescriptorTypes.DEVICE))

        # Send a nonsense request, and validate that it's stalled.
        handshake, data = yield from self.control_request_in(0x80, 30, length=10)
        self.assertEqual(handshake, USBPacketID.STALL)

        # Send a set-address request; we'll apply an arbitrary address 0x31.
        yield from self.set_address(0x31)
        self.assertEqual(self.address, 0x31)

        # Read our device descriptor.
        handshake, data = yield from self.get_descriptor(DescriptorTypes.DEVICE, length=18)
        self.assertEqual(handshake, USBPacketID.ACK)
        self.assertEqual(bytes(data), self.descriptors.get_descriptor_bytes(DescriptorTypes.DEVICE))

        # Read our device qualifier descriptor.
        for _ in range(3):
            handshake, data = yield from self.get_descriptor(DescriptorTypes.DEVICE_QUALIFIER, length=10)
            self.assertEqual(handshake, USBPacketID.STALL)

        # Read our configuration descriptor (no subordinates).
        handshake, data = yield from self.get_descriptor(DescriptorTypes.CONFIGURATION, length=9)
        self.assertEqual(handshake, USBPacketID.ACK)
        self.assertEqual(bytes(data), self.descriptors.get_descriptor_bytes(DescriptorTypes.CONFIGURATION)[0:9])

        # Read our configuration descriptor (with subordinates).
        handshake, data = yield from self.get_descriptor(DescriptorTypes.CONFIGURATION, length=32)
        self.assertEqual(handshake, USBPacketID.ACK)
        self.assertEqual(bytes(data), self.descriptors.get_descriptor_bytes(DescriptorTypes.CONFIGURATION))

        # Read our string descriptors.
        for i in range(4):
            handshake, data = yield from self.get_descriptor(DescriptorTypes.STRING, index=i, length=255)
            self.assertEqual(handshake, USBPacketID.ACK)
            self.assertEqual(bytes(data), self.descriptors.get_descriptor_bytes(DescriptorTypes.STRING, index=i))

        # Set our configuration...
        status_pid = yield from self.set_configuration(1)
        self.assertEqual(status_pid, USBPacketID.DATA1)

        # ... and ensure it's applied.
        handshake, configuration = yield from self.get_configuration()
        self.assertEqual(handshake, USBPacketID.ACK)
        self.assertEqual(configuration, [1], "device did not accept configuration!")


class LongDescriptorTest(USBDeviceTest):
    """ :meta private: """

    FRAGMENT_UNDER_TEST = USBDevice
    FRAGMENT_ARGUMENTS = {'handle_clocking': False}

    def initialize_signals(self):

        # Keep our device from resetting.
        yield self.utmi.line_state.eq(0b01)

        # Have our USB device connected.
        yield self.dut.connect.eq(1)

        # Pretend our PHY is always ready to accept data,
        # so we can move forward quickly.
        yield self.utmi.tx_ready.eq(1)


    def provision_dut(self, dut):
        self.descriptors = descriptors = DeviceDescriptorCollection()

        with descriptors.DeviceDescriptor() as d:
            d.idVendor           = 0x1209
            d.idProduct          = 0x0001

            d.iManufacturer      = "LUNA"
            d.iProduct           = "Test Device"
            d.iSerialNumber      = "1234"

            d.bNumConfigurations = 1

        # Provide a core configuration descriptor for testing.
        with descriptors.ConfigurationDescriptor() as c:

            with c.InterfaceDescriptor() as i:
                i.bInterfaceNumber = 0

                for n in range(15):

                    with i.EndpointDescriptor() as e:
                        e.bEndpointAddress = n
                        e.wMaxPacketSize   = 512

                    with i.EndpointDescriptor() as e:
                        e.bEndpointAddress = 0x80 | n
                        e.wMaxPacketSize   = 512

        dut.add_standard_control_endpoint(descriptors)

    @usb_domain_test_case
    def test_long_descriptor(self):
        descriptor = self.descriptors.get_descriptor_bytes(DescriptorTypes.CONFIGURATION)

        # Read our configuration descriptor (no subordinates).
        handshake, data = yield from self.get_descriptor(DescriptorTypes.CONFIGURATION, length=len(descriptor))
        self.assertEqual(handshake, USBPacketID.ACK)
        self.assertEqual(bytes(data), descriptor)
        self.assertEqual(len(data), len(descriptor))

    @usb_domain_test_case
    def test_descriptor_zlp(self):
        # Try requesting a long descriptor, but using a length that is a
        # multiple of the endpoint's maximum packet length. This should cause
        # the device to return some number of packets with the maximum packet
        # length, followed by a zero-length packet to terminate the
        # transaction.

        descriptor = self.descriptors.get_descriptor_bytes(DescriptorTypes.CONFIGURATION)

        # Try requesting a single and three max-sized packet.
        for factor in [1, 3]:
            request_length = self.max_packet_size_ep0 * factor
            handshake, data = yield from self.get_descriptor(DescriptorTypes.CONFIGURATION, length=request_length)
            self.assertEqual(handshake, USBPacketID.ACK)
            self.assertEqual(bytes(data), descriptor[0:request_length])
            self.assertEqual(len(data), request_length)


class RuntimeDescriptorTest(USBDeviceTest):
    """ :meta private:

    Device mixing ROM descriptors with a runtime (gateware-generated) descriptor;
    exercises the GetDescriptorHandlerMux path.
    """

    FRAGMENT_UNDER_TEST = USBDevice
    FRAGMENT_ARGUMENTS = {'handle_clocking': False}

    SERIAL = "RT42"

    def initialize_signals(self):
        yield self.utmi.line_state.eq(0b01)
        yield self.dut.connect.eq(1)
        yield self.utmi.tx_ready.eq(1)

    def provision_dut(self, dut):
        from luna.gateware.usb.usb2.descriptor import USBDescriptorStreamGenerator

        serial = self.SERIAL
        class RuntimeSerial(USBDescriptorStreamGenerator):
            def __init__(self):
                payload = serial.encode("utf-16-le")
                super().__init__(bytes([2 + len(payload), 0x03]) + payload)

        self.descriptors = descriptors = DeviceDescriptorCollection()

        with descriptors.DeviceDescriptor() as d:
            d.idVendor           = 0x1209
            d.idProduct          = 0x0001
            d.iManufacturer      = "LUNA"
            d.iProduct           = "Test Device"
            d.bNumConfigurations = 1

        with descriptors.ConfigurationDescriptor() as c:
            with c.InterfaceDescriptor() as i:
                i.bInterfaceNumber = 0

        descriptors.add_descriptor(RuntimeSerial, index=3, descriptor_type=DescriptorTypes.STRING)
        dut.add_standard_control_endpoint(descriptors)

    @usb_domain_test_case
    def test_language_descriptor(self):
        handshake, data = yield from self.get_descriptor(DescriptorTypes.STRING, index=0, length=255)
        self.assertEqual(handshake, USBPacketID.ACK)
        self.assertEqual(bytes(data), b"\x04\x03\x09\x04")

    @usb_domain_test_case
    def test_runtime_descriptor(self):
        handshake, data = yield from self.get_descriptor(DescriptorTypes.STRING, index=3, length=255)
        self.assertEqual(handshake, USBPacketID.ACK)
        payload = self.SERIAL.encode("utf-16-le")
        self.assertEqual(bytes(data), bytes([2 + len(payload), 0x03]) + payload)

    @usb_domain_test_case
    def test_rom_descriptor(self):
        descriptor = self.descriptors.get_descriptor_bytes(DescriptorTypes.DEVICE)
        handshake, data = yield from self.get_descriptor(DescriptorTypes.DEVICE, length=len(descriptor))
        self.assertEqual(handshake, USBPacketID.ACK)
        self.assertEqual(bytes(data), descriptor)

    @usb_domain_test_case
    def test_missing_descriptor_stalls(self):
        handshake, data = yield from self.get_descriptor(DescriptorTypes.STRING, index=7, length=255)
        self.assertEqual(handshake, USBPacketID.STALL)

        # The device should still answer normally afterwards.
        handshake, data = yield from self.get_descriptor(DescriptorTypes.STRING, index=0, length=255)
        self.assertEqual(handshake, USBPacketID.ACK)
        self.assertEqual(bytes(data), b"\x04\x03\x09\x04")


class MissingDescriptorTest(LongDescriptorTest):
    """ :meta private: ROM-only device; requests for absent descriptors must STALL. """

    @usb_domain_test_case
    def test_missing_descriptor_stalls(self):
        handshake, data = yield from self.get_descriptor(DescriptorTypes.STRING, index=9, length=255)
        self.assertEqual(handshake, USBPacketID.STALL)
        handshake, data = yield from self.get_descriptor(0x2A, index=0, length=255)
        self.assertEqual(handshake, USBPacketID.STALL)

        descriptor = self.descriptors.get_descriptor_bytes(DescriptorTypes.DEVICE)
        handshake, data = yield from self.get_descriptor(DescriptorTypes.DEVICE, length=len(descriptor))
        self.assertEqual(handshake, USBPacketID.ACK)
        self.assertEqual(bytes(data), descriptor)


class MicrosoftOS10DescriptorTest(USBDeviceTest):
    """ :meta private: Microsoft OS 1.0 descriptor ROM handler. """

    FRAGMENT_UNDER_TEST = USBDevice
    FRAGMENT_ARGUMENTS = {'handle_clocking': False}

    VENDOR_CODE = 0xEE

    def initialize_signals(self):
        yield self.utmi.line_state.eq(0b01)
        yield self.dut.connect.eq(1)
        yield self.utmi.tx_ready.eq(1)

    def provision_dut(self, dut):
        from usb_protocol.emitters.descriptors.microsoft10 import MicrosoftOS10DescriptorCollection
        from luna.gateware.usb.request.windows import MicrosoftOS10RequestHandler

        descriptors = DeviceDescriptorCollection()
        with descriptors.DeviceDescriptor() as d:
            d.idVendor = 0x1209; d.idProduct = 0x0001; d.bNumConfigurations = 1
        with descriptors.ConfigurationDescriptor() as c:
            with c.InterfaceDescriptor() as i:
                i.bInterfaceNumber = 0

        self.msft = msft = MicrosoftOS10DescriptorCollection()
        with msft.ExtendedCompatIDDescriptor() as d:
            # Three function sections: 88 bytes, i.e. more than one 64-byte packet.
            for n, compat in enumerate(['WINUSB', 'RNDIS', 'MTP']):
                with d.Function() as f:
                    f.bFirstInterfaceNumber = n
                    f.compatibleID          = compat

        control_ep = dut.add_standard_control_endpoint(descriptors)
        control_ep.add_request_handler(MicrosoftOS10RequestHandler(msft, request_code=self.VENDOR_CODE))

    def compat_id_descriptor(self):
        return dict(self.msft)[4]

    @usb_domain_test_case
    def test_compat_id_descriptor(self):
        descriptor = self.compat_id_descriptor()
        self.assertGreater(len(descriptor), 64)

        for length in [len(descriptor), 16, 64, 255]:
            handshake, data = yield from self.control_request_in(0xC0, self.VENDOR_CODE, value=0, index=4, length=length)
            self.assertEqual(handshake, USBPacketID.ACK)
            self.assertEqual(bytes(data), descriptor[:length], f"length={length} got {len(data)} bytes")

    @usb_domain_test_case
    def test_missing_descriptor_stalls(self):
        # No extended properties descriptor (index 5) was provided.
        handshake, data = yield from self.control_request_in(0xC1, self.VENDOR_CODE, value=0, index=5, length=64)
        self.assertEqual(handshake, USBPacketID.STALL)

        handshake, data = yield from self.control_request_in(0xC0, self.VENDOR_CODE, value=0, index=4, length=255)
        self.assertEqual(handshake, USBPacketID.ACK)
        self.assertEqual(bytes(data), self.compat_id_descriptor())


class MicrosoftOS10RomDescriptorTest(MicrosoftOS10DescriptorTest):
    """ :meta private: Microsoft OS 1.0 descriptors served from the standard descriptor ROM. """

    def provision_dut(self, dut):
        from usb_protocol.emitters.descriptors.microsoft10 import MicrosoftOS10DescriptorCollection
        from usb_protocol.types.descriptors.microsoft10 import RegistryTypes

        descriptors = DeviceDescriptorCollection()
        with descriptors.DeviceDescriptor() as d:
            d.idVendor = 0x1209; d.idProduct = 0x0001; d.bNumConfigurations = 1
        with descriptors.ConfigurationDescriptor() as c:
            with c.InterfaceDescriptor() as i:
                i.bInterfaceNumber = 0
        self.descriptors = descriptors

        self.msft = msft = MicrosoftOS10DescriptorCollection()
        with msft.ExtendedCompatIDDescriptor() as d:
            for n, compat in enumerate(['WINUSB', 'RNDIS', 'MTP']):
                with d.Function() as f:
                    f.bFirstInterfaceNumber = n
                    f.compatibleID          = compat
        with msft.ExtendedPropertiesDescriptor() as d:
            with d.Property() as p:
                p.dwPropertyDataType = RegistryTypes.REG_SZ
                p.PropertyName       = "DeviceInterfaceGUID"
                p.PropertyData       = "{88bae032-5a81-49f0-bc3d-a4ff138216d6}"

        dut.add_standard_control_endpoint(descriptors,
            ms_os10_descriptors=msft, ms_os10_vendor_code=self.VENDOR_CODE)

    @usb_domain_test_case
    def test_missing_descriptor_stalls(self):
        # Both descriptors exist here: check the extended properties one instead...
        descriptor = dict(self.msft)[5]
        self.assertGreater(len(descriptor), 64)
        for length in [len(descriptor), 10, 128]:
            handshake, data = yield from self.control_request_in(0xC1, self.VENDOR_CODE, value=0, index=5, length=length)
            self.assertEqual(handshake, USBPacketID.ACK)
            self.assertEqual(bytes(data), descriptor[:length])

        # ... and that other vendor requests are still left unhandled (stalled).
        handshake, data = yield from self.control_request_in(0xC0, self.VENDOR_CODE, value=0, index=6, length=64)
        self.assertEqual(handshake, USBPacketID.STALL)
        handshake, data = yield from self.control_request_in(0xC0, self.VENDOR_CODE + 1, value=0, index=4, length=64)
        self.assertEqual(handshake, USBPacketID.STALL)

    @usb_domain_test_case
    def test_hidden_descriptor_type(self):
        # The descriptor type used internally for the Microsoft descriptors must not be readable
        # through a standard GET_DESCRIPTOR request.
        for descriptor_type in (4, 5):
            handshake, data = yield from self.get_descriptor(descriptor_type, index=0, length=255)
            self.assertEqual(handshake, USBPacketID.STALL)

        # Standard descriptors are still served normally.
        descriptor = self.descriptors.get_descriptor_bytes(DescriptorTypes.DEVICE)
        handshake, data = yield from self.get_descriptor(DescriptorTypes.DEVICE, length=len(descriptor))
        self.assertEqual(handshake, USBPacketID.ACK)
        self.assertEqual(bytes(data), descriptor)
