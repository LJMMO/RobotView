using System;

namespace RobotCommGateway
{
    internal static class Program
    {
        private const int DefaultRpcPort = 17840;
        private const int DefaultPushPort = 17841;

        public static void Main(string[] args)
        {
            var rpcPort = DefaultRpcPort;
            var pushPort = DefaultPushPort;
            foreach (var arg in args)
            {
                if (arg.StartsWith("--rpc=", StringComparison.OrdinalIgnoreCase) &&
                    int.TryParse(arg.Substring(6), out var parsedRpc))
                {
                    rpcPort = parsedRpc;
                }
                else if (arg.StartsWith("--push=", StringComparison.OrdinalIgnoreCase) &&
                         int.TryParse(arg.Substring(7), out var parsedPush))
                {
                    pushPort = parsedPush;
                }
            }

            using (var host = new GatewayHost(rpcPort, pushPort))
            {
                host.Start();
                Console.WriteLine("RobotCommGateway running. RPC={0} Push={1}", rpcPort, pushPort);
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
