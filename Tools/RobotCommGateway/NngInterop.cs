using System;
using System.Runtime.InteropServices;
using System.Text;

namespace RobotCommGateway
{
    /// <summary>
    /// nng 的最小 P/Invoke 绑定。
    ///
    /// 只绑定网关真正需要的几个入口：rep0（RPC）、pub0（点值推送）、收发与关闭。
    /// 不引 NuGet 绑定包是为了保住 .NET Framework 4.5.1 目标框架 —— nng 的托管绑定
    /// 都要求 netstandard2.0（4.6.1+），升级框架的收益不足以抵消风险。
    ///
    /// nng.dll 不放在网关目录：按仓库规则动态库只允许出现在 bin\x64(d)，因此由
    /// 宿主用 --native-dir 告知位置，启动时 SetDllDirectory 一次。
    /// </summary>
    internal static class NngInterop
    {
        private const string NngLibrary = "nng.dll";

        public const int FlagAlloc = 1;
        public const int FlagNonBlock = 2;

        public const int ErrTimedOut = 5; // NNG_ETIMEDOUT
        public const int ErrClosed = 7;   // NNG_ECLOSED

        public const string OptRecvTimeout = "recv-timeout";
        public const string OptSendTimeout = "send-timeout";
        public const string OptSubSubscribe = "sub:subscribe";

        [StructLayout(LayoutKind.Sequential)]
        public struct NngSocket
        {
            public uint Id;
        }

        [DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
        private static extern bool SetDllDirectoryW(string path);

        private static bool nativeDirectorySet_;

        /// <summary>宿主传入的 bin\x64(d) 目录，必须在任何 nng 调用之前设置。</summary>
        public static void SetNativeDirectory(string directory)
        {
            if (nativeDirectorySet_ || string.IsNullOrWhiteSpace(directory))
            {
                return;
            }
            SetDllDirectoryW(directory);
            nativeDirectorySet_ = true;
        }

        [DllImport(NngLibrary, CallingConvention = CallingConvention.Cdecl)]
        public static extern int nng_rep0_open(out NngSocket socket);

        [DllImport(NngLibrary, CallingConvention = CallingConvention.Cdecl)]
        public static extern int nng_pub0_open(out NngSocket socket);

        [DllImport(NngLibrary, CallingConvention = CallingConvention.Cdecl)]
        public static extern int nng_listen(
            NngSocket socket,
            [MarshalAs(UnmanagedType.LPStr)] string url,
            IntPtr listener,
            int flags);

        [DllImport(NngLibrary, CallingConvention = CallingConvention.Cdecl)]
        public static extern int nng_close(NngSocket socket);

        [DllImport(NngLibrary, CallingConvention = CallingConvention.Cdecl)]
        public static extern int nng_socket_set_ms(
            NngSocket socket,
            [MarshalAs(UnmanagedType.LPStr)] string option,
            int milliseconds);

        [DllImport(NngLibrary, CallingConvention = CallingConvention.Cdecl)]
        public static extern int nng_recv(
            NngSocket socket,
            out IntPtr buffer,
            out UIntPtr size,
            int flags);

        [DllImport(NngLibrary, CallingConvention = CallingConvention.Cdecl)]
        public static extern int nng_send(
            NngSocket socket,
            byte[] buffer,
            UIntPtr size,
            int flags);

        [DllImport(NngLibrary, CallingConvention = CallingConvention.Cdecl)]
        public static extern void nng_free(IntPtr buffer, UIntPtr size);

        [DllImport(NngLibrary, EntryPoint = "nng_strerror", CallingConvention = CallingConvention.Cdecl)]
        private static extern IntPtr nng_strerror_native(int error);

        public static string StrError(int error)
        {
            var pointer = nng_strerror_native(error);
            return pointer == IntPtr.Zero ? "unknown" : Marshal.PtrToStringAnsi(pointer);
        }

        public static string TakeString(IntPtr buffer, UIntPtr size)
        {
            var length = (int)size.ToUInt32();
            if (buffer == IntPtr.Zero || length <= 0)
            {
                return string.Empty;
            }
            var bytes = new byte[length];
            Marshal.Copy(buffer, bytes, 0, length);
            return Encoding.UTF8.GetString(bytes);
        }
    }
}
