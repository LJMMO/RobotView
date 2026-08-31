using System;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using Newtonsoft.Json;
using Newtonsoft.Json.Linq;

namespace RobotCommGateway
{
    internal sealed class RpcServer
    {
        private readonly int port_;
        private readonly Func<JObject, string> handler_;
        private TcpListener listener_;
        private Thread acceptThread_;
        private volatile bool running_;

        public RpcServer(int port, Func<JObject, string> handler)
        {
            port_ = port;
            handler_ = handler;
        }

        public void Start()
        {
            running_ = true;
            listener_ = new TcpListener(IPAddress.Loopback, port_);
            listener_.Start();
            acceptThread_ = new Thread(AcceptLoop)
            {
                IsBackground = true,
                Name = "RobotCommGateway.Rpc"
            };
            acceptThread_.Start();
        }

        public void Stop()
        {
            running_ = false;
            try
            {
                listener_?.Stop();
            }
            catch
            {
            }
        }

        private void AcceptLoop()
        {
            while (running_)
            {
                try
                {
                    var client = listener_.AcceptTcpClient();
                    ThreadPool.QueueUserWorkItem(_ => HandleClient(client));
                }
                catch (SocketException)
                {
                    if (!running_)
                    {
                        break;
                    }
                }
                catch (ObjectDisposedException)
                {
                    break;
                }
            }
        }

        private void HandleClient(TcpClient client)
        {
            using (client)
            using (var stream = client.GetStream())
            {
                var buffer = new byte[8192];
                var pending = new StringBuilder();
                while (running_ && client.Connected)
                {
                    var read = stream.Read(buffer, 0, buffer.Length);
                    if (read <= 0)
                    {
                        break;
                    }

                    pending.Append(Encoding.UTF8.GetString(buffer, 0, read));
                    while (true)
                    {
                        var text = pending.ToString();
                        var newline = text.IndexOf('\n');
                        if (newline < 0)
                        {
                            break;
                        }

                        var line = text.Substring(0, newline).Trim();
                        pending.Remove(0, newline + 1);
                        if (line.Length == 0)
                        {
                            continue;
                        }

                        var response = ProcessLine(line);
                        var bytes = Encoding.UTF8.GetBytes(response + "\n");
                        stream.Write(bytes, 0, bytes.Length);
                    }
                }
            }
        }

        private string ProcessLine(string line)
        {
            try
            {
                var request = JObject.Parse(line);
                return handler_(request);
            }
            catch (Exception ex)
            {
                return Fail(ex.Message);
            }
        }

        public static string Ok(object payload)
        {
            return JsonConvert.SerializeObject(payload);
        }

        public static string Fail(string message)
        {
            return JsonConvert.SerializeObject(new { success = false, message });
        }
    }
}
