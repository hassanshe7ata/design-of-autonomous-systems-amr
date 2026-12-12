function slBusOut = Range(msgIn, slBusOut, varargin)
%#codegen
%   Copyright 2021-2022 The MathWorks, Inc.
    currentlength = length(slBusOut.header);
    for iter=1:currentlength
        slBusOut.header(iter) = bus_conv_fcns.ros2.msgToBus.std_msgs.Header(msgIn.header(iter),slBusOut(1).header(iter),varargin{:});
    end
    slBusOut.header = bus_conv_fcns.ros2.msgToBus.std_msgs.Header(msgIn.header,slBusOut(1).header,varargin{:});
    slBusOut.radiation_type = uint8(msgIn.radiation_type);
    slBusOut.field_of_view = single(msgIn.field_of_view);
    slBusOut.min_range = single(msgIn.min_range);
    slBusOut.max_range = single(msgIn.max_range);
    slBusOut.range = single(msgIn.range);
end
