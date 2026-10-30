using System;

namespace RobotCommGateway
{
    internal static class ModbusAddressHelper
    {
        public static string Normalize(string address, string dataType, string modbusArea)
        {
            if (string.IsNullOrWhiteSpace(address))
            {
                return address;
            }

            var trimmed = address.Trim();
            if (trimmed.IndexOf("x=", StringComparison.OrdinalIgnoreCase) >= 0)
            {
                return trimmed;
            }

            var areaCode = ResolveAreaCode(dataType, modbusArea);
            // HSL x= is function code. 1/2/3/4 match READ FCs; writes must strip this via ToWriteAddress.
            return "x=" + areaCode + ";" + trimmed;
        }

        public static string ToWriteAddress(string address)
        {
            if (string.IsNullOrWhiteSpace(address))
            {
                return address;
            }

            string station = null;
            var hasOffset = false;
            var offset = 0;
            foreach (var rawPart in address.Split(';'))
            {
                var part = rawPart.Trim();
                if (part.Length == 0)
                {
                    continue;
                }
                if (part.StartsWith("s=", StringComparison.OrdinalIgnoreCase))
                {
                    station = part.Substring(2);
                }
                else if (part.StartsWith("x=", StringComparison.OrdinalIgnoreCase))
                {
                    continue;
                }
                else if (int.TryParse(part, out offset))
                {
                    hasOffset = true;
                }
            }

            if (!hasOffset)
            {
                return address.Trim();
            }

            var body = offset.ToString();
            return string.IsNullOrEmpty(station) ? body : ("s=" + station + ";" + body);
        }

        public static bool CanWrite(string address, out string error)
        {
            error = null;
            int areaCode;
            int offset;
            if (!TryParse(address, out areaCode, out offset))
            {
                return true;
            }
            if (areaCode == 2)
            {
                error = "离散输入不能写入";
                return false;
            }
            if (areaCode == 4)
            {
                error = "输入寄存器不能写入";
                return false;
            }
            return true;
        }

        public static bool TryParse(string normalizedAddress, out int areaCode, out int offset)
        {
            areaCode = 0;
            offset = 0;
            if (string.IsNullOrWhiteSpace(normalizedAddress))
            {
                return false;
            }

            var trimmed = normalizedAddress.Trim();
            var semiIndex = trimmed.IndexOf(';');
            if (semiIndex < 0)
            {
                return int.TryParse(trimmed, out offset);
            }

            var areaPart = trimmed.Substring(0, semiIndex);
            var offsetPart = trimmed.Substring(semiIndex + 1);
            if (!areaPart.StartsWith("x=", StringComparison.OrdinalIgnoreCase))
            {
                return false;
            }

            if (!int.TryParse(areaPart.Substring(2), out areaCode))
            {
                return false;
            }

            return int.TryParse(offsetPart, out offset);
        }

        public static string BuildAddress(int areaCode, int offset)
        {
            return "x=" + areaCode + ";" + offset;
        }

        public static int ParseOffset(string address)
        {
            int areaCode;
            int offset;
            if (TryParse(address, out areaCode, out offset))
            {
                return offset;
            }
            int parsed;
            return int.TryParse((address ?? string.Empty).Trim(), out parsed) ? parsed : 0;
        }

        public static int RangeCount(string startAddress, string endAddress)
        {
            if (string.IsNullOrWhiteSpace(endAddress))
            {
                return 1;
            }
            var start = ParseOffset(startAddress);
            var end = ParseOffset(endAddress);
            if (end < start)
            {
                var tmp = start;
                start = end;
                end = tmp;
            }
            var count = end - start + 1;
            if (count < 1)
            {
                return 1;
            }
            if (count > 125)
            {
                return 125;
            }
            return count;
        }

        private static int ResolveAreaCode(string dataType, string modbusArea)
        {
            if (!string.IsNullOrWhiteSpace(modbusArea) &&
                !string.Equals(modbusArea, "auto", StringComparison.OrdinalIgnoreCase))
            {
                switch (modbusArea.Trim().ToLowerInvariant())
                {
                case "coil":
                    return 1;
                case "discreteinput":
                case "discrete":
                    return 2;
                case "holdingregister":
                case "holding":
                    return 3;
                case "inputregister":
                case "input":
                    return 4;
                }
            }

            var type = (dataType ?? "int").Trim().ToLowerInvariant();
            return type == "bool" ? 1 : 3;
        }
    }
}
