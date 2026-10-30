using System;

namespace RobotCommGateway
{
    internal static class Program
    {
        // 同机默认走 IPC（Windows 上映射为命名管道），比 TCP 环回少一层协议栈。
        private const string DefaultRpcUrl = "ipc://robot-comm-gateway-rpc";
        private const string DefaultPushUrl = "ipc://robot-comm-gateway-push";

        public static void Main(string[] args)
        {
            var rpcUrl = DefaultRpcUrl;
            var pushUrl = DefaultPushUrl;
            var nativeDir = string.Empty;
            foreach (var arg in args)
            {
                if (arg.StartsWith("--rpc-url=", StringComparison.OrdinalIgnoreCase))
                {
                    rpcUrl = arg.Substring("--rpc-url=".Length);
                }
                else if (arg.StartsWith("--push-url=", StringComparison.OrdinalIgnoreCase))
                {
                    pushUrl = arg.Substring("--push-url=".Length);
                }
                else if (arg.StartsWith("--native-dir=", StringComparison.OrdinalIgnoreCase))
                {
                    nativeDir = arg.Substring("--native-dir=".Length);
                }
            }

            // 必须早于任何 nng 调用：nng.dll 只允许放在 bin\x64(d)，由宿主告知具体是哪个。
            NngInterop.SetNativeDirectory(nativeDir);

            using (var host = new GatewayHost(rpcUrl, pushUrl))
            {
                host.Start();
                Console.WriteLine("RobotCommGateway running. RPC={0} Push={1}", rpcUrl, pushUrl);
                Console.CancelKeyPress += (_, e) =>
                {
                    e.Cancel = true;
                    host.Stop();
                };
                while (host.IsRunning)
                {
                    System.Threading.Thread.Sleep(200);
                }
            }
        }
    }
}
