#
# This file is part of LUNA.
#
# Copyright (c) 2020 Great Scott Gadgets <info@greatscottgadgets.com>
# SPDX-License-Identifier: BSD-3-Clause
""" Standard, full-gateware control request handlers. """

import os
import operator
import functools
from typing import Iterable, Callable

from luna.gateware.test import utils

from amaranth               import *
from amaranth.hdl.ast       import Value, Const
from usb_protocol.types     import USBStandardFeatures, USBStandardRequests, USBRequestRecipient, USBRequestType
from usb_protocol.emitters  import DeviceDescriptorCollection

from ..usb2.request         import RequestHandlerInterface, USBRequestHandler
from ..usb2.descriptor      import GetDescriptorHandlerDistributed, GetDescriptorHandlerBlock, GetDescriptorHandlerMux
from ..stream               import USBInStreamInterface
from ...stream.generator    import StreamSerializer
from .                      import SetupPacket
from .control               import ControlRequestHandler


class StandardRequestHandler(ControlRequestHandler):
    """ Pure-gateware USB setup request handler. Implements the standard requests required for enumeration.

    Parameters
    ----------
    descriptors: DeviceDescriptorCollection
        The DeviceDescriptorCollection that contains our descriptors.
    max_packet_size: int, optional
        The maximum packet size for the endpoint associated with this handler.
    blacklist:  iterable of functions that accept a SetupPacket and return a boolean
        Collection of functions that determine if a given packet will be handled by this request handler.
    avoid_blockram: int, optional
        If True, placing data into block RAM will be avoided.
    ms_os10_descriptors: MicrosoftOS10DescriptorCollection, optional
        If provided, Microsoft OS 1.0 descriptor requests (vendor requests with ``ms_os10_vendor_code``,
        index 4 or 5) are answered by this handler, from the same descriptor ROM as the standard
        descriptors. This is a cheaper alternative to a separate ``MicrosoftOS10RequestHandler``.
        The matching OS string descriptor (string index 0xEE) must still be part of ``descriptors``.
    ms_os10_vendor_code: int, optional
        The vendor request code (bMS_VendorCode) advertised in the OS string descriptor.

     """

    # Microsoft OS 1.0 descriptors are identified by their request index: 4 (Extended Compat ID)
    # or 5 (Extended Properties).
    _MS_OS10_INDEXES = (4, 5)

    def __init__(self, descriptors: DeviceDescriptorCollection, max_packet_size=64, avoid_blockram=None, blacklist: Iterable[Callable[[SetupPacket], Value]] = (),
                 ms_os10_descriptors=None, ms_os10_vendor_code=0xEE):
        self.descriptors      = descriptors
        self._max_packet_size = max_packet_size
        self._avoid_blockram  = avoid_blockram
        self._blacklist = blacklist
        self._ms_os10_descriptors = ms_os10_descriptors
        self._ms_os10_vendor_code = ms_os10_vendor_code
        self._ms_os10_type        = None

        # If we don't have a value for avoiding blockrams; defer to the environment.
        if self._avoid_blockram is None:
            self._avoid_blockram = os.getenv("LUNA_AVOID_BLOCKRAM", False)

        super().__init__()

    
    def _descriptor_entries(self):
        """ Returns a list of (type, index, descriptor) for all descriptors to serve.

        Microsoft OS 1.0 descriptors, if any, are stored under an otherwise unused descriptor type
        (which a standard GET_DESCRIPTOR request is never allowed to read), with index 0 for the
        Extended Compat ID descriptor and 1 for the Extended Properties descriptor.
        """
        entries = list(self.descriptors)

        if self._ms_os10_descriptors is not None:
            # Use an unused type that is never requested on its own (INTERFACE, ENDPOINT, ...),
            # and keep it small, as the descriptor ROM holds one table entry per type number.
            used_types = {int(type_number) for type_number, _, _ in entries}
            self._ms_os10_type = next(t for t in (4, 5, *range(8, 15)) if t not in used_types)

            for request_index, descriptor in self._ms_os10_descriptors:
                if request_index not in self._MS_OS10_INDEXES:
                    raise ValueError(f"unsupported Microsoft OS 1.0 descriptor index {request_index}")
                entries.append((self._ms_os10_type, request_index - self._MS_OS10_INDEXES[0], descriptor))

        return entries


    def get_descriptor_handler_submodule(self):
        all_descriptors = self._descriptor_entries()

        # The distributed handler supports a combination of fixed and runtime descriptors directly...
        if self._avoid_blockram:
            return GetDescriptorHandlerDistributed(all_descriptors, max_packet_length=self._max_packet_size)

        # ...but the block handler does not. In this case, first we split the descriptors into two 
        # collections: fixed descriptors (for the ROM) and runtime descriptors. 
        #
        # Note: the runtime descriptors are kept as a plain list rather than a DeviceDescriptorCollection.
        # Iterating a DeviceDescriptorCollection automatically adds a language (STRING 0) descriptor;
        # doing so here would create a second STRING 0 responder alongside the one in the ROM, with
        # both handlers driving the shared tx stream at the same time.
        fixed_descriptors       = DeviceDescriptorCollection()
        runtime_descriptors     = []
        for type_number, index, descriptor in all_descriptors:
            if isinstance(descriptor, bytes):
                fixed_descriptors.add_descriptor(descriptor, index=index, descriptor_type=type_number)
            else:
                runtime_descriptors.append((type_number, index, descriptor))
        has_runtime_descriptors = bool(runtime_descriptors)

        # If there are runtime descriptors, we add a get descriptor multiplexer and a distributed handler.
        if has_runtime_descriptors:
            handler_mux = GetDescriptorHandlerMux()
            handler_mux.add_descriptor_handler(GetDescriptorHandlerBlock(fixed_descriptors, max_packet_length=self._max_packet_size))
            handler_mux.add_descriptor_handler(GetDescriptorHandlerDistributed(runtime_descriptors, max_packet_length=self._max_packet_size))
            return handler_mux
        else:
            return GetDescriptorHandlerBlock(fixed_descriptors, max_packet_length=self._max_packet_size)


    def elaborate(self, platform):
        m = Module()
        interface = self.interface

        # Create convenience aliases for our interface components.
        setup               = interface.setup
        handshake_generator = interface.handshakes_out
        tx                  = interface.tx


        #
        # Submodules
        #
        # Handler for Get Descriptor requests; responds with our various fixed descriptors.
        m.submodules.get_descriptor = get_descriptor_handler = self.get_descriptor_handler_submodule()
        m.d.comb += get_descriptor_handler.length.eq(setup.length)

        # Optional Microsoft OS 1.0 requests, which we serve from our descriptor ROM.
        with_ms_os10 = self._ms_os10_type is not None
        ms_os10_request = Signal()
        if with_ms_os10:
            m.d.usb += ms_os10_request.eq(
                (setup.type == USBRequestType.VENDOR) &
                (setup.request == self._ms_os10_vendor_code) & (
                    ((setup.recipient == USBRequestRecipient.DEVICE)    & (setup.index == 4)) |
                    ((setup.recipient == USBRequestRecipient.INTERFACE) & (setup.index == 5)))
            )
            with m.If(ms_os10_request):
                m.d.comb += get_descriptor_handler.value.eq(Cat(setup.index == 5, Const(0, 7), Const(self._ms_os10_type, 8)))
            with m.Else():
                m.d.comb += get_descriptor_handler.value.eq(setup.value)
        else:
            m.d.comb += get_descriptor_handler.value.eq(setup.value)

        # Handler for various small-constant-response requests (GET_CONFIGURATION, GET_STATUS).
        m.submodules.transmitter = transmitter = \
            StreamSerializer(data_length=2, domain="usb", stream_type=USBInStreamInterface, max_length_width=2)


        #
        # SETUP decode.
        #
        # The SETUP packet is latched and stable for the whole control transfer,
        # so decode it into registers: this keeps the type / blacklist / feature
        # compares out of the claim, TX and handshake paths. `received` is
        # delayed by one cycle to stay aligned with the registered decode.
        type_standard        = Signal()
        blacklisted          = Signal()
        received             = Signal()
        clear_feature_stall  = Signal()
        m.d.usb += [
            type_standard       .eq(setup.type == USBRequestType.STANDARD),
            blacklisted         .eq(functools.reduce(operator.__or__, (f(setup) for f in self._blacklist), Const(0))),
            received            .eq(setup.received),
            # For now, we only implement clearing ENDPOINT_HALT.
            clear_feature_stall .eq((setup.recipient != USBRequestRecipient.ENDPOINT) |
                                    (setup.value     != USBStandardFeatures.ENDPOINT_HALT)),
        ]

        #
        # Handlers.
        #
        with m.If(type_standard | ms_os10_request):

            # Only handle setup packet if not blacklisted
            m.d.comb += interface.claim.eq(ms_os10_request | ~blacklisted)

            with m.FSM(domain="usb"):

                # IDLE -- not handling any active request
                with m.State('IDLE'):

                    m.d.usb += [
                        # Start at the beginning of our next / fresh GET_DESCRIPTOR request.
                        get_descriptor_handler.start_position  .eq(0),

                        # Always start our responses with DATA1 pids, per [USB 2.0: 8.5.3].
                        self.interface.tx_data_pid             .eq(1)
                    ]

                    # If we've received a new setup packet, handle it.
                    with m.If(received):

                        # Microsoft OS 1.0 descriptor requests are served like GET_DESCRIPTOR.
                        with m.If(ms_os10_request):
                            m.next = 'GET_DESCRIPTOR'

                        with m.Elif(~blacklisted):

                            # Select which standard packet we're going to handler.
                            with m.Switch(setup.request):

                                with m.Case(USBStandardRequests.GET_STATUS):
                                    m.next = 'GET_STATUS'
                                with m.Case(USBStandardRequests.CLEAR_FEATURE):
                                    m.next = 'CLEAR_FEATURE'
                                with m.Case(USBStandardRequests.SET_ADDRESS):
                                    m.next = 'SET_ADDRESS'
                                with m.Case(USBStandardRequests.SET_CONFIGURATION):
                                    m.next = 'SET_CONFIGURATION'
                                with m.Case(USBStandardRequests.GET_DESCRIPTOR):
                                    # The type holding the Microsoft descriptors isn't readable directly.
                                    if with_ms_os10:
                                        with m.If(setup.value[8:16] == self._ms_os10_type):
                                            m.next = 'UNHANDLED'
                                        with m.Else():
                                            m.next = 'GET_DESCRIPTOR'
                                    else:
                                        m.next = 'GET_DESCRIPTOR'
                                with m.Case(USBStandardRequests.GET_CONFIGURATION):
                                    m.next = 'GET_CONFIGURATION'
                                with m.Default():
                                    m.next = 'UNHANDLED'


                # GET_STATUS -- Fetch the device's status.
                # For now, we'll always return '0'.
                with m.State('GET_STATUS'):
                    # TODO: handle reporting endpoint stall status
                    # TODO: copy the remote wakeup and bus-powered attributes from bmAttributes of the relevant descriptor?
                    self.handle_simple_data_request(m, transmitter, 0, length=2)

                with m.State('CLEAR_FEATURE'):
                    # Provide an response to the STATUS stage.
                    with m.If(interface.status_requested):

                        # If our stall condition is met, stall; otherwise, send a ZLP [USB 8.5.3].
                        with m.If(clear_feature_stall):
                            m.d.comb += handshake_generator.stall.eq(1)
                        with m.Else():
                            m.d.comb += self.send_zlp()

                    # Accept the relevant value after the packet is ACK'd...
                    with m.If(interface.handshakes_in.ack):
                        m.d.comb += [
                            interface.clear_endpoint_halt.enable   .eq(1),
                            interface.clear_endpoint_halt.direction.eq(setup.index[7]),
                            interface.clear_endpoint_halt.number   .eq(setup.index[0:4]),
                        ]

                        # ... and then return to idle.
                        m.next = 'IDLE'

                # SET_ADDRESS -- The host is trying to assign us an address.
                with m.State('SET_ADDRESS'):
                    self.handle_register_write_request(m, interface.new_address, interface.address_changed)


                # SET_CONFIGURATION -- The host is trying to select an active configuration.
                with m.State('SET_CONFIGURATION'):
                    # TODO: stall if we don't have a relevant configuration
                    self.handle_register_write_request(m, interface.new_config, interface.config_changed)


                # GET_DESCRIPTOR -- The host is asking for a USB descriptor -- for us to "self describe".
                with m.State('GET_DESCRIPTOR'):
                    # Keep track of whether we've sent a packet we're expecting an ACK to.
                    expecting_ack = Signal()

                    m.d.comb += [
                        get_descriptor_handler.tx  .attach(tx),
                        handshake_generator.stall  .eq(get_descriptor_handler.stall)
                    ]

                    # Respond to our data stage with a descriptor...
                    with m.If(interface.data_requested):
                        m.d.comb += get_descriptor_handler.start.eq(1)
                        m.d.usb += expecting_ack.eq(1)

                    # Each time we receive an ACK, advance in our descriptor.
                    # This allows us to send descriptors with >64B of content.
                    with m.If(interface.handshakes_in.ack & expecting_ack):

                        # NOTE: this logic might need to be scaled by bytes-per-word for USB3, if it's ever used.
                        # For now, we're not using it on USB3 at all, since we assume descriptors always fit in a
                        # USB3 packet.
                        next_start_position = get_descriptor_handler.start_position + self._max_packet_size
                        m.d.usb += [

                            # We've received an ACK; so mark the section we've sent of the descriptor as
                            # received, and move forward...
                            get_descriptor_handler.start_position  .eq(next_start_position),

                            # ... and toggle our data PID.
                            self.interface.tx_data_pid             .eq(~self.interface.tx_data_pid),

                            # We've got the ACK we expected.
                            expecting_ack                          .eq(0),
                        ]

                    # ... and ACK our status stage.
                    with m.If(interface.status_requested):
                        m.d.comb += handshake_generator.ack.eq(1)
                        m.next = 'IDLE'

                    # If the requested descriptor doesn't exist, the request is terminated by STALLing the data stage.
                    with m.If(get_descriptor_handler.stall):
                        m.d.usb += expecting_ack.eq(0)
                        m.next = 'IDLE'

                # GET_CONFIGURATION -- The host is asking for the active configuration number.
                with m.State('GET_CONFIGURATION'):
                    self.handle_simple_data_request(m, transmitter, interface.active_config)


                # UNHANDLED -- we've received a request we're not prepared to handle
                with m.State('UNHANDLED'):

                    # When we next have an opportunity to stall, do so,
                    # and then return to idle.
                    with m.If(interface.data_requested | interface.status_requested):
                        m.d.comb += handshake_generator.stall.eq(1)
                        m.next = 'IDLE'

        return m
