using System;
using HslCommunication;
using HslCommunication.Core;
using HslCommunication.ModBus;
using HslCommunication.Profinet.Siemens;

namespace RobotCommGateway
{
    internal sealed class DeviceSession
    {
        private readonly IReadWriteNet client_;
        private readonly ModbusTcpNet modbusClient_;
        private readonly ModbusTcpServer modbusServer_;
        private readonly object sync_ = new object();

        public DeviceSession(IReadWriteNet client, Func<OperateResult> connect, Action close)
        {
            client_ = client;
            modbusClient_ = client as ModbusTcpNet;
            modbusServer_ = null;
            connect_ = connect;
            close_ = close;
        }

        public DeviceSession(ModbusTcpServer server, Func<OperateResult> connect, Action close)
        {
            modbusServer_ = server;
            client_ = null;
            modbusClient_ = null;
            connect_ = connect;
            close_ = close;
        }

        private readonly Func<OperateResult> connect_;
        private readonly Action close_;

        public IReadWriteNet Client => client_;
        public bool IsModbusServer => modbusServer_ != null;

        public OperateResult Connect()
        {
            lock (sync_)
            {
                return connect_();
            }
        }

        public void Close()
        {
            lock (sync_)
            {
                close_();
            }
        }

        public OperateResult<bool> ReadBool(string address)
        {
            lock (sync_)
            {
                if (modbusServer_ != null)
                {
                    try
                    {
                        return OperateResult.CreateSuccessResult(modbusServer_.ReadCoil(address));
                    }
                    catch (Exception ex)
                    {
                        return new OperateResult<bool>(ex.Message);
                    }
                }
                return client_.ReadBool(address);
            }
        }

        public OperateResult<short> ReadInt16(string address)
        {
            lock (sync_)
            {
                if (modbusServer_ != null)
                {
                    return modbusServer_.ReadInt16(address);
                }
                return client_.ReadInt16(address);
            }
        }

        public OperateResult<short[]> ReadInt16Block(string address, ushort length)
        {
            lock (sync_)
            {
                if (modbusServer_ != null)
                {
                    return modbusServer_.ReadInt16(address, length);
                }
                return client_.ReadInt16(address, length);
            }
        }

        public OperateResult<bool[]> ReadBoolBlock(string address, ushort length)
        {
            lock (sync_)
            {
                if (modbusServer_ != null)
                {
                    try
                    {
                        var values = new bool[length];
                        int areaCode;
                        int offset;
                        if (!ModbusAddressHelper.TryParse(address, out areaCode, out offset))
                        {
                            return new OperateResult<bool[]>("Invalid coil address");
                        }

                        for (ushort i = 0; i < length; ++i)
                        {
                            var coilAddress = ModbusAddressHelper.BuildAddress(areaCode, offset + i);
                            values[i] = modbusServer_.ReadCoil(coilAddress);
                        }
                        return OperateResult.CreateSuccessResult(values);
                    }
                    catch (Exception ex)
                    {
                        return new OperateResult<bool[]>(ex.Message);
                    }
                }
                return client_.ReadBool(address, length);
            }
        }

        public OperateResult<float> ReadFloat(string address)
        {
            lock (sync_)
            {
                if (modbusServer_ != null)
                {
                    return modbusServer_.ReadFloat(address);
                }
                return client_.ReadFloat(address);
            }
        }

        public OperateResult Write(string address, bool value)
        {
            lock (sync_)
            {
                return WriteUnlockedBool(address, value);
            }
        }

        public OperateResult Write(string address, short value)
        {
            lock (sync_)
            {
                return WriteUnlockedInt16(address, value);
            }
        }

        public OperateResult WriteFillInt16(string address, ushort length, short value)
        {
            lock (sync_)
            {
                string writeError;
                if (!ModbusAddressHelper.CanWrite(address, out writeError))
                {
                    return new OperateResult(writeError);
                }

                if (length <= 1)
                {
                    return WriteUnlockedInt16(address, value);
                }

                int areaCode;
                int offset;
                if (!ModbusAddressHelper.TryParse(address, out areaCode, out offset))
                {
                    return WriteUnlockedInt16(address, value);
                }

                for (ushort index = 0; index < length; ++index)
                {
                    var itemAddress = ModbusAddressHelper.ToWriteAddress(
                        ModbusAddressHelper.BuildAddress(areaCode, offset + index));
                    var result = WriteUnlockedInt16(itemAddress, value);
                    if (!result.IsSuccess)
                    {
                        return result;
                    }
                }
                return OperateResult.CreateSuccessResult();
            }
        }

        public OperateResult WriteFillBool(string address, ushort length, bool value)
        {
            lock (sync_)
            {
                string writeError;
                if (!ModbusAddressHelper.CanWrite(address, out writeError))
                {
                    return new OperateResult(writeError);
                }

                if (length <= 1)
                {
                    return WriteUnlockedBool(address, value);
                }

                int areaCode;
                int offset;
                if (!ModbusAddressHelper.TryParse(address, out areaCode, out offset))
                {
                    return WriteUnlockedBool(address, value);
                }

                for (ushort index = 0; index < length; ++index)
                {
                    var itemAddress = ModbusAddressHelper.ToWriteAddress(
                        ModbusAddressHelper.BuildAddress(areaCode, offset + index));
                    var result = WriteUnlockedBool(itemAddress, value);
                    if (!result.IsSuccess)
                    {
                        return result;
                    }
                }
                return OperateResult.CreateSuccessResult();
            }
        }

        private OperateResult WriteUnlockedInt16(string address, short value)
        {
            address = ModbusAddressHelper.ToWriteAddress(address);
            if (modbusServer_ != null)
            {
                return modbusServer_.Write(address, value);
            }
            if (modbusClient_ != null)
            {
                var result = modbusClient_.WriteOneRegister(address, value);
                if (result.IsSuccess)
                {
                    return result;
                }
                return modbusClient_.Write(address, value);
            }
            return client_.Write(address, value);
        }

        private OperateResult WriteUnlockedBool(string address, bool value)
        {
            address = ModbusAddressHelper.ToWriteAddress(address);
            if (modbusServer_ != null)
            {
                try
                {
                    modbusServer_.WriteCoil(address, value);
                    return OperateResult.CreateSuccessResult();
                }
                catch (Exception ex)
                {
                    return new OperateResult(ex.Message);
                }
            }
            return client_.Write(address, value);
        }
    }

    internal static class DriverFactory
    {
        public static DeviceSession Create(
            string driver,
            string role,
            string host,
            int port,
            byte unitId,
            string plcType)
        {
            var isServer = string.Equals(role, "Server", StringComparison.OrdinalIgnoreCase);

            if (string.Equals(driver, "ModbusTcp", StringComparison.OrdinalIgnoreCase))
            {
                if (isServer)
                {
                    var server = new ModbusTcpServer
                    {
                        Station = unitId,
                        DataFormat = DataFormat.BADC
                    };
                    var listenPort = port > 0 ? port : 502;
                    return new DeviceSession(
                        server,
                        () =>
                        {
                            try
                            {
                                server.ServerStart(listenPort);
                                return OperateResult.CreateSuccessResult();
                            }
                            catch (Exception ex)
                            {
                                return new OperateResult(ex.Message);
                            }
                        },
                        () => server.ServerClose());
                }

                var modbus = new ModbusTcpNet(host, port, unitId)
                {
                    // ReverseWordTransform + ABCD swaps int16 bytes twice; BADC matches standard Modbus BE registers.
                    DataFormat = DataFormat.BADC
                };
                return new DeviceSession(modbus, () => modbus.ConnectServer(), () => modbus.ConnectClose());
            }

            if (string.Equals(driver, "SiemensS7", StringComparison.OrdinalIgnoreCase))
            {
                var cpu = SiemensPLCS.S1200;
                if (!string.IsNullOrWhiteSpace(plcType))
                {
                    if (plcType.IndexOf("1500", StringComparison.OrdinalIgnoreCase) >= 0)
                    {
                        cpu = SiemensPLCS.S1500;
                    }
                    else if (plcType.IndexOf("300", StringComparison.OrdinalIgnoreCase) >= 0)
                    {
                        cpu = SiemensPLCS.S300;
                    }
                    else if (plcType.IndexOf("400", StringComparison.OrdinalIgnoreCase) >= 0)
                    {
                        cpu = SiemensPLCS.S400;
                    }
                    else if (plcType.IndexOf("200", StringComparison.OrdinalIgnoreCase) >= 0)
                    {
                        cpu = SiemensPLCS.S200;
                    }
                }

                var s7 = new SiemensS7Net(cpu, host)
                {
                    Port = port > 0 ? port : 102
                };
                return new DeviceSession(s7, () => s7.ConnectServer(), () => s7.ConnectClose());
            }

            throw new ArgumentException("Unsupported driver: " + driver);
        }
    }
}
