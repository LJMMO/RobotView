using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Linq;
using HslCommunication.Core;

namespace RobotCommGateway
{
    internal sealed class GatewayHost : IDisposable
    {
        private readonly string rpcUrl_;
        private readonly string pushUrl_;
        private readonly ConcurrentDictionary<string, DeviceSession> sessions_ =
            new ConcurrentDictionary<string, DeviceSession>(StringComparer.OrdinalIgnoreCase);
        private readonly ConcurrentDictionary<string, EndpointState> endpoints_ =
            new ConcurrentDictionary<string, EndpointState>(StringComparer.OrdinalIgnoreCase);

        private RpcServer rpcServer_;
        private PushPublisher pushPublisher_;

        public GatewayHost(string rpcUrl, string pushUrl)
        {
            rpcUrl_ = rpcUrl;
            pushUrl_ = pushUrl;
        }

        public bool IsRunning { get; private set; }

        public void Start()
        {
            pushPublisher_ = new PushPublisher(pushUrl_, endpoints_);
            pushPublisher_.AttachSessions(sessions_);
            pushPublisher_.Start();

            rpcServer_ = new RpcServer(rpcUrl_, HandleRequest);
            rpcServer_.Start();
            IsRunning = true;
        }

        public void Stop()
        {
            IsRunning = false;
            rpcServer_?.Stop();
            pushPublisher_?.Stop();

            foreach (var pair in sessions_)
            {
                pair.Value.Close();
            }
            sessions_.Clear();
            endpoints_.Clear();
        }

        public void Dispose()
        {
            Stop();
        }

        private string HandleRequest(Newtonsoft.Json.Linq.JObject request)
        {
            var op = request.Value<string>("op") ?? string.Empty;
            switch (op.ToLowerInvariant())
            {
            case "ping":
                return RpcServer.Ok(new { op = "ping", success = true, message = "pong" });
            case "connect":
                return Connect(request);
            case "disconnect":
                return Disconnect(request);
            case "read":
                return ReadValue(request);
            case "write":
                return WriteValue(request);
            case "subscribe":
                return Subscribe(request);
            case "subscribebatch":
            case "syncsubscriptions":
                return SyncSubscriptions(request);
            case "unsubscribe":
                return Unsubscribe(request);
            default:
                return RpcServer.Fail("Unknown op: " + op);
            }
        }

        private string Connect(Newtonsoft.Json.Linq.JObject request)
        {
            var sessionId = request.Value<string>("sessionId");
            if (string.IsNullOrWhiteSpace(sessionId))
            {
                return RpcServer.Fail("sessionId required");
            }

            var driver = request.Value<string>("driver") ?? "ModbusTcp";
            var host = request.Value<string>("host") ?? "127.0.0.1";
            var port = request.Value<int?>("port") ?? 502;
            var unitId = (byte)(request.Value<int?>("unitId") ?? 1);
            var plcType = request.Value<string>("plcType") ?? "S1200";
            var role = request.Value<string>("role") ?? "Client";

            try
            {
                DeviceSession session;
                if (sessions_.TryGetValue(sessionId, out session))
                {
                    session.Close();
                    sessions_.TryRemove(sessionId, out _);
                }

                session = DriverFactory.Create(driver, role, host, port, unitId, plcType);
                var connect = session.Connect();
                if (!connect.IsSuccess)
                {
                    return RpcServer.Fail(connect.Message);
                }

                sessions_[sessionId] = session;
                return RpcServer.Ok(new { op = "connect", success = true, sessionId });
            }
            catch (Exception ex)
            {
                return RpcServer.Fail(ex.Message);
            }
        }

        private string Disconnect(Newtonsoft.Json.Linq.JObject request)
        {
            var sessionId = request.Value<string>("sessionId");
            if (string.IsNullOrWhiteSpace(sessionId))
            {
                return RpcServer.Fail("sessionId required");
            }

            if (sessions_.TryRemove(sessionId, out var session))
            {
                session.Close();
            }

            var removeKeys = new List<string>();
            foreach (var pair in endpoints_)
            {
                if (string.Equals(pair.Value.SessionId, sessionId, StringComparison.OrdinalIgnoreCase))
                {
                    removeKeys.Add(pair.Key);
                }
            }
            foreach (var key in removeKeys)
            {
                endpoints_.TryRemove(key, out _);
            }

            return RpcServer.Ok(new { op = "disconnect", success = true, sessionId });
        }

        private DeviceSession ResolveSession(Newtonsoft.Json.Linq.JObject request, out EndpointState endpoint)
        {
            endpoint = null;
            var endpointId = request.Value<string>("endpointId");
            if (!string.IsNullOrWhiteSpace(endpointId) && endpoints_.TryGetValue(endpointId, out endpoint))
            {
                DeviceSession session;
                if (sessions_.TryGetValue(endpoint.SessionId, out session))
                {
                    return session;
                }
                return null;
            }

            var sessionId = request.Value<string>("sessionId");
            if (!string.IsNullOrWhiteSpace(sessionId) && sessions_.TryGetValue(sessionId, out var direct))
            {
                return direct;
            }
            return null;
        }

        private static int ResolveLength(Newtonsoft.Json.Linq.JObject request, EndpointState endpoint, string address)
        {
            var addressEnd = request != null
                ? (request.Value<string>("addressEnd") ?? endpoint?.AddressEnd)
                : endpoint?.AddressEnd;
            if (request != null && request.Value<int?>("length") != null)
            {
                var requested = request.Value<int>("length");
                if (requested < 1)
                {
                    return 1;
                }
                return requested > 125 ? 125 : requested;
            }
            return ModbusAddressHelper.RangeCount(address, addressEnd);
        }

        private static object ScalarWriteValue(Newtonsoft.Json.Linq.JToken raw, bool isBool)
        {
            if (raw == null)
            {
                return isBool ? (object)false : (short)0;
            }
            if (raw.Type == Newtonsoft.Json.Linq.JTokenType.Array)
            {
                var first = raw.First;
                raw = first ?? raw;
            }
            return isBool ? (object)Convert.ToBoolean(raw) : Convert.ToInt16(raw);
        }

        private string ReadValue(Newtonsoft.Json.Linq.JObject request)
        {
            EndpointState endpoint;
            var session = ResolveSession(request, out endpoint);
            if (session == null)
            {
                return RpcServer.Fail("Session not connected");
            }

            var address = request.Value<string>("address") ?? endpoint?.Address;
            var type = (request.Value<string>("type") ?? endpoint?.DataType ?? "int").ToLowerInvariant();
            var modbusArea = request.Value<string>("modbusArea") ?? endpoint?.ModbusArea ?? "auto";
            if (string.IsNullOrWhiteSpace(address))
            {
                return RpcServer.Fail("address required");
            }

            address = ModbusAddressHelper.Normalize(address, type, modbusArea);
            var length = (ushort)ResolveLength(request, endpoint, address);

            try
            {
                if (type == "bool")
                {
                    if (length <= 1)
                    {
                        var result = session.ReadBool(address);
                        return result.IsSuccess
                            ? RpcServer.Ok(new { op = "read", success = true, value = result.Content })
                            : RpcServer.Fail(result.Message);
                    }
                    var block = session.ReadBoolBlock(address, length);
                    return block.IsSuccess
                        ? RpcServer.Ok(new { op = "read", success = true, value = block.Content })
                        : RpcServer.Fail(block.Message);
                }
                else
                {
                    if (length <= 1)
                    {
                        var result = session.ReadInt16(address);
                        return result.IsSuccess
                            ? RpcServer.Ok(new { op = "read", success = true, value = result.Content })
                            : RpcServer.Fail(result.Message);
                    }
                    var block = session.ReadInt16Block(address, length);
                    return block.IsSuccess
                        ? RpcServer.Ok(new { op = "read", success = true, value = block.Content })
                        : RpcServer.Fail(block.Message);
                }
            }
            catch (Exception ex)
            {
                return RpcServer.Fail(ex.Message);
            }
        }

        private string WriteValue(Newtonsoft.Json.Linq.JObject request)
        {
            EndpointState endpoint;
            var session = ResolveSession(request, out endpoint);
            if (session == null)
            {
                return RpcServer.Fail("Session not connected");
            }

            var address = request.Value<string>("address") ?? endpoint?.Address;
            var type = (request.Value<string>("type") ?? endpoint?.DataType ?? "int").ToLowerInvariant();
            var modbusArea = request.Value<string>("modbusArea") ?? endpoint?.ModbusArea ?? "auto";
            if (string.IsNullOrWhiteSpace(address))
            {
                return RpcServer.Fail("address required");
            }
            if (!request.ContainsKey("value"))
            {
                return RpcServer.Fail("value required");
            }

            address = ModbusAddressHelper.Normalize(address, type, modbusArea);
            var length = (ushort)ResolveLength(request, endpoint, address);

            try
            {
                if (type == "bool")
                {
                    var value = Convert.ToBoolean(ScalarWriteValue(request["value"], true));
                    var result = session.WriteFillBool(address, length, value);
                    if (result.IsSuccess && endpoint != null)
                    {
                        object stored = length <= 1 ? (object)value : Enumerable.Repeat(value, length).ToArray();
                        endpoint.LastValue = stored;
                        endpoint.HeldValue = stored;
                        endpoint.HeldUntilUtc = DateTime.UtcNow.AddMilliseconds(1500);
                    }
                    return result.IsSuccess
                        ? RpcServer.Ok(new { op = "write", success = true })
                        : RpcServer.Fail(result.Message);
                }
                else
                {
                    var value = Convert.ToInt16(ScalarWriteValue(request["value"], false));
                    var result = session.WriteFillInt16(address, length, value);
                    if (result.IsSuccess && endpoint != null)
                    {
                        object stored = length <= 1 ? (object)value : Enumerable.Repeat(value, length).ToArray();
                        endpoint.LastValue = stored;
                        endpoint.HeldValue = stored;
                        endpoint.HeldUntilUtc = DateTime.UtcNow.AddMilliseconds(1500);
                    }
                    return result.IsSuccess
                        ? RpcServer.Ok(new { op = "write", success = true })
                        : RpcServer.Fail(result.Message);
                }
            }
            catch (Exception ex)
            {
                return RpcServer.Fail(ex.Message);
            }
        }

        private string Subscribe(Newtonsoft.Json.Linq.JObject request)
        {
            var endpointId = request.Value<string>("endpointId");
            var sessionId = request.Value<string>("sessionId");
            var address = request.Value<string>("address");
            if (string.IsNullOrWhiteSpace(endpointId) ||
                string.IsNullOrWhiteSpace(sessionId) ||
                string.IsNullOrWhiteSpace(address))
            {
                return RpcServer.Fail("endpointId, sessionId, address required");
            }

            if (!sessions_.ContainsKey(sessionId))
            {
                return RpcServer.Fail("Session not connected");
            }

            var addressEnd = request.Value<string>("addressEnd");
            var state = new EndpointState
            {
                EndpointId = endpointId,
                SessionId = sessionId,
                Address = address,
                AddressEnd = addressEnd,
                Length = ModbusAddressHelper.RangeCount(address, addressEnd),
                DataType = request.Value<string>("type") ?? "int",
                ModbusArea = request.Value<string>("modbusArea") ?? "auto",
                PollMs = Math.Max(20, request.Value<int?>("pollMs") ?? 100),
                PushKey = request.Value<string>("pushKey") ?? endpointId,
                NextPollUtc = DateTime.MinValue
            };
            endpoints_[endpointId] = state;
            return RpcServer.Ok(new { op = "subscribe", success = true, endpointId });
        }

        private string SyncSubscriptions(Newtonsoft.Json.Linq.JObject request)
        {
            var endpointArray = request.Value<Newtonsoft.Json.Linq.JArray>("endpoints");
            if (endpointArray == null)
            {
                return RpcServer.Fail("endpoints array required");
            }

            var desired = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
            var initialValues = new List<object>();

            foreach (var token in endpointArray)
            {
                var item = token as Newtonsoft.Json.Linq.JObject;
                if (item == null)
                {
                    continue;
                }

                var endpointId = item.Value<string>("endpointId");
                var sessionId = item.Value<string>("sessionId");
                var address = item.Value<string>("address");
                if (string.IsNullOrWhiteSpace(endpointId) ||
                    string.IsNullOrWhiteSpace(sessionId) ||
                    string.IsNullOrWhiteSpace(address))
                {
                    continue;
                }

                if (!sessions_.ContainsKey(sessionId))
                {
                    return RpcServer.Fail("Session not connected: " + sessionId);
                }

                desired.Add(endpointId);
                EndpointState previous;
                endpoints_.TryGetValue(endpointId, out previous);

                var addressEnd = item.Value<string>("addressEnd");
                var state = new EndpointState
                {
                    EndpointId = endpointId,
                    SessionId = sessionId,
                    Address = address,
                    AddressEnd = addressEnd,
                    Length = ModbusAddressHelper.RangeCount(address, addressEnd),
                    DataType = item.Value<string>("type") ?? "int",
                    ModbusArea = item.Value<string>("modbusArea") ?? "auto",
                    PollMs = Math.Max(20, item.Value<int?>("pollMs") ?? 100),
                    PushKey = item.Value<string>("pushKey") ?? endpointId,
                    LastValue = previous != null ? previous.LastValue : null,
                    HeldValue = previous != null ? previous.HeldValue : null,
                    HeldUntilUtc = previous != null ? previous.HeldUntilUtc : DateTime.MinValue,
                    NextPollUtc = DateTime.MinValue
                };
                endpoints_[endpointId] = state;

                DeviceSession session;
                if (sessions_.TryGetValue(sessionId, out session) &&
                    EndpointPollEngine.TryPollSingle(session, state, out var value))
                {
                    state.LastValue = value;
                    initialValues.Add(new { endpointId, value });
                }
            }

            foreach (var key in endpoints_.Keys.ToList())
            {
                if (!desired.Contains(key))
                {
                    endpoints_.TryRemove(key, out _);
                }
            }

            return RpcServer.Ok(new
            {
                op = "syncSubscriptions",
                success = true,
                count = desired.Count,
                values = initialValues
            });
        }

        private string Unsubscribe(Newtonsoft.Json.Linq.JObject request)
        {
            var endpointId = request.Value<string>("endpointId");
            if (string.IsNullOrWhiteSpace(endpointId))
            {
                return RpcServer.Fail("endpointId required");
            }
            endpoints_.TryRemove(endpointId, out _);
            return RpcServer.Ok(new { op = "unsubscribe", success = true, endpointId });
        }

        internal sealed class EndpointState
        {
            public string EndpointId { get; set; }
            public string SessionId { get; set; }
            public string Address { get; set; }
            public string AddressEnd { get; set; }
            public int Length { get; set; }
            public string DataType { get; set; }
            public string ModbusArea { get; set; }
            public int PollMs { get; set; }
            public string PushKey { get; set; }
            public object LastValue { get; set; }
            public object HeldValue { get; set; }
            public DateTime HeldUntilUtc { get; set; }
            public DateTime NextPollUtc { get; set; }
        }
    }
}
