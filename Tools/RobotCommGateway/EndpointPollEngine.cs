using System;
using System.Collections.Generic;
using System.Linq;

namespace RobotCommGateway
{
    internal sealed class EndpointPollEngine
    {
        public delegate void PublishChangeHandler(
            string pushKey,
            string endpointId,
            object value,
            IList<EndpointChange> batchChanges);

        public sealed class EndpointChange
        {
            public string PushKey { get; set; }
            public string EndpointId { get; set; }
            public object Value { get; set; }
        }

        public static IList<EndpointChange> PollSession(
            DeviceSession session,
            IList<GatewayHost.EndpointState> endpoints,
            DateTime now)
        {
            var changes = new List<EndpointChange>();
            if (session == null || endpoints == null || endpoints.Count == 0)
            {
                return changes;
            }

            var due = new List<GatewayHost.EndpointState>();
            foreach (var endpoint in endpoints)
            {
                if (endpoint.NextPollUtc <= now)
                {
                    due.Add(endpoint);
                }
            }

            if (due.Count == 0)
            {
                return changes;
            }

            foreach (var endpoint in due)
            {
                endpoint.NextPollUtc = now.AddMilliseconds(endpoint.PollMs);
            }

            var processed = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
            PollInt16Blocks(session, due, processed, changes);
            PollBoolBlocks(session, due, processed, changes);

            foreach (var endpoint in due)
            {
                if (processed.Contains(endpoint.EndpointId))
                {
                    continue;
                }

                if (TryPollSingle(session, endpoint, out var value))
                {
                    TryRecordChange(endpoint, value, changes);
                }
            }

            return changes;
        }

        public static bool TryPollSingle(
            DeviceSession session,
            GatewayHost.EndpointState endpoint,
            out object value)
        {
            value = null;
            if (session == null || endpoint == null)
            {
                return false;
            }

            try
            {
                var type = (endpoint.DataType ?? "int").ToLowerInvariant();
                var address = ModbusAddressHelper.Normalize(
                    endpoint.Address,
                    type,
                    endpoint.ModbusArea ?? "auto");
                var length = endpoint.Length > 0
                    ? endpoint.Length
                    : ModbusAddressHelper.RangeCount(endpoint.Address, endpoint.AddressEnd);
                if (length < 1)
                {
                    length = 1;
                }

                switch (type)
                {
                case "bool":
                {
                    if (length <= 1)
                    {
                        var result = session.ReadBool(address);
                        if (!result.IsSuccess)
                        {
                            return false;
                        }
                        value = result.Content;
                        return true;
                    }
                    var block = session.ReadBoolBlock(address, (ushort)length);
                    if (!block.IsSuccess || block.Content == null)
                    {
                        return false;
                    }
                    value = block.Content;
                    return true;
                }
                default:
                {
                    if (length <= 1)
                    {
                        var result = session.ReadInt16(address);
                        if (!result.IsSuccess)
                        {
                            return false;
                        }
                        value = result.Content;
                        return true;
                    }
                    var block = session.ReadInt16Block(address, (ushort)length);
                    if (!block.IsSuccess || block.Content == null)
                    {
                        return false;
                    }
                    value = block.Content;
                    return true;
                }
                }
            }
            catch
            {
                return false;
            }
        }

        private static void PollInt16Blocks(
            DeviceSession session,
            IList<GatewayHost.EndpointState> due,
            ISet<string> processed,
            IList<EndpointChange> changes)
        {
            var points = new List<RegisterPoint>();
            foreach (var endpoint in due)
            {
                if (!IsInt16Endpoint(endpoint, out var areaCode, out var offset, out var normalized))
                {
                    continue;
                }

                if (endpoint.Length > 1)
                {
                    continue;
                }

                if (areaCode != 3 && areaCode != 4)
                {
                    continue;
                }

                points.Add(new RegisterPoint
                {
                    Endpoint = endpoint,
                    AreaCode = areaCode,
                    Offset = offset,
                    Normalized = normalized
                });
            }

            foreach (var group in GroupContiguous(points))
            {
                var start = group[0];
                var startAddress = ModbusAddressHelper.BuildAddress(start.AreaCode, start.Offset);
                var length = (ushort)group.Count;
                var result = session.ReadInt16Block(startAddress, length);
                if (!result.IsSuccess || result.Content == null)
                {
                    continue;
                }

                for (var i = 0; i < group.Count && i < result.Content.Length; ++i)
                {
                    var endpoint = group[i].Endpoint;
                    processed.Add(endpoint.EndpointId);
                    TryRecordChange(endpoint, result.Content[i], changes);
                }
            }
        }

        private static void PollBoolBlocks(
            DeviceSession session,
            IList<GatewayHost.EndpointState> due,
            ISet<string> processed,
            IList<EndpointChange> changes)
        {
            var points = new List<RegisterPoint>();
            foreach (var endpoint in due)
            {
                var type = (endpoint.DataType ?? "int").ToLowerInvariant();
                if (type != "bool")
                {
                    continue;
                }

                if (endpoint.Length > 1)
                {
                    continue;
                }

                var normalized = ModbusAddressHelper.Normalize(
                    endpoint.Address,
                    type,
                    endpoint.ModbusArea ?? "auto");
                if (!ModbusAddressHelper.TryParse(normalized, out var areaCode, out var offset))
                {
                    continue;
                }

                if (areaCode != 1 && areaCode != 2)
                {
                    continue;
                }

                points.Add(new RegisterPoint
                {
                    Endpoint = endpoint,
                    AreaCode = areaCode,
                    Offset = offset,
                    Normalized = normalized
                });
            }

            foreach (var group in GroupContiguous(points))
            {
                var start = group[0];
                var startAddress = ModbusAddressHelper.BuildAddress(start.AreaCode, start.Offset);
                var length = (ushort)group.Count;
                var result = session.ReadBoolBlock(startAddress, length);
                if (!result.IsSuccess || result.Content == null)
                {
                    continue;
                }

                for (var i = 0; i < group.Count && i < result.Content.Length; ++i)
                {
                    var endpoint = group[i].Endpoint;
                    processed.Add(endpoint.EndpointId);
                    TryRecordChange(endpoint, result.Content[i], changes);
                }
            }
        }

        private static bool IsInt16Endpoint(
            GatewayHost.EndpointState endpoint,
            out int areaCode,
            out int offset,
            out string normalized)
        {
            areaCode = 0;
            offset = 0;
            normalized = null;
            var type = (endpoint.DataType ?? "int").ToLowerInvariant();
            if (type == "bool")
            {
                return false;
            }

            normalized = ModbusAddressHelper.Normalize(
                endpoint.Address,
                type,
                endpoint.ModbusArea ?? "auto");
            return ModbusAddressHelper.TryParse(normalized, out areaCode, out offset);
        }

        private static IEnumerable<List<RegisterPoint>> GroupContiguous(List<RegisterPoint> points)
        {
            if (points.Count == 0)
            {
                yield break;
            }

            var ordered = points
                .OrderBy(point => point.AreaCode)
                .ThenBy(point => point.Offset)
                .ToList();

            var current = new List<RegisterPoint> { ordered[0] };
            for (var i = 1; i < ordered.Count; ++i)
            {
                var previous = ordered[i - 1];
                var next = ordered[i];
                if (next.AreaCode == previous.AreaCode && next.Offset == previous.Offset + 1)
                {
                    current.Add(next);
                    continue;
                }

                yield return current;
                current = new List<RegisterPoint> { next };
            }

            yield return current;
        }

        private static void TryRecordChange(
            GatewayHost.EndpointState endpoint,
            object value,
            IList<EndpointChange> changes)
        {
            if (endpoint.HeldUntilUtc > DateTime.UtcNow && endpoint.HeldValue != null)
            {
                if (!ValuesEqual(endpoint.HeldValue, value))
                {
                    return;
                }
                endpoint.HeldUntilUtc = DateTime.MinValue;
            }

            if (ValuesEqual(endpoint.LastValue, value))
            {
                return;
            }

            endpoint.LastValue = value;
            changes.Add(new EndpointChange
            {
                PushKey = endpoint.PushKey,
                EndpointId = endpoint.EndpointId,
                Value = value
            });
        }

        private static bool ValuesEqual(object left, object right)
        {
            if (Equals(left, right))
            {
                return true;
            }
            if (left == null || right == null)
            {
                return false;
            }

            var leftArray = AsObjectArray(left);
            var rightArray = AsObjectArray(right);
            if (leftArray != null && rightArray != null)
            {
                if (leftArray.Length != rightArray.Length)
                {
                    return false;
                }
                for (var index = 0; index < leftArray.Length; ++index)
                {
                    int itemLeft;
                    int itemRight;
                    if (TryToInt(leftArray[index], out itemLeft) && TryToInt(rightArray[index], out itemRight))
                    {
                        if (itemLeft != itemRight)
                        {
                            return false;
                        }
                        continue;
                    }
                    if (!Equals(leftArray[index], rightArray[index]))
                    {
                        return false;
                    }
                }
                return true;
            }
            int leftInt;
            int rightInt;
            if (TryToInt(left, out leftInt) && TryToInt(right, out rightInt))
            {
                return leftInt == rightInt;
            }
            return string.Equals(Convert.ToString(left), Convert.ToString(right), StringComparison.OrdinalIgnoreCase);
        }

        private static object[] AsObjectArray(object value)
        {
            var array = value as Array;
            if (array != null)
            {
                var items = new object[array.Length];
                for (var index = 0; index < array.Length; ++index)
                {
                    items[index] = array.GetValue(index);
                }
                return items;
            }
            return null;
        }

        private static bool TryToInt(object value, out int result)
        {
            try
            {
                result = Convert.ToInt32(value);
                return true;
            }
            catch
            {
                result = 0;
                return false;
            }
        }

        private sealed class RegisterPoint
        {
            public GatewayHost.EndpointState Endpoint { get; set; }
            public int AreaCode { get; set; }
            public int Offset { get; set; }
            public string Normalized { get; set; }
        }
    }
}
