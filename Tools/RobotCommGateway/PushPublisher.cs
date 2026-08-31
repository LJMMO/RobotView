using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using Newtonsoft.Json;

namespace RobotCommGateway
{
    internal sealed class PushPublisher
    {
        public const string WildcardPushKey = "*";

        private readonly int port_;
        private readonly ConcurrentDictionary<string, GatewayHost.EndpointState> endpoints_;
        private readonly ConcurrentDictionary<string, List<TcpClient>> subscribers_ =
            new ConcurrentDictionary<string, List<TcpClient>>(StringComparer.OrdinalIgnoreCase);
        private readonly List<TcpClient> wildcardSubscribers_ = new List<TcpClient>();
        private readonly object wildcardLock_ = new object();

        private TcpListener listener_;
        private Thread acceptThread_;
        private Thread pollThread_;
        private volatile bool running_;
        private Func<string, DeviceSession> sessionResolver_;

        public PushPublisher(
            int port,
            ConcurrentDictionary<string, GatewayHost.EndpointState> endpoints)
        {
            port_ = port;
            endpoints_ = endpoints;
        }

        public void AttachSessions(ConcurrentDictionary<string, DeviceSession> sessions)
        {
            sessionResolver_ = sessionId =>
            {
                DeviceSession session;
                sessions.TryGetValue(sessionId, out session);
                return session;
            };
        }

        public void Start()
        {
            running_ = true;
            listener_ = new TcpListener(IPAddress.Loopback, port_);
            listener_.Start();
            acceptThread_ = new Thread(AcceptLoop)
            {
                IsBackground = true,
                Name = "RobotCommGateway.PushAccept"
            };
            acceptThread_.Start();

            pollThread_ = new Thread(PollLoop)
            {
                IsBackground = true,
                Name = "RobotCommGateway.PushPoll"
            };
            pollThread_.Start();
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
                    ThreadPool.QueueUserWorkItem(_ => RegisterSubscriber(client));
                }
                catch
                {
                    if (!running_)
                    {
                        break;
                    }
                }
            }
        }

        private void RegisterSubscriber(TcpClient client)
        {
            try
            {
                var buffer = new byte[4096];
                var stream = client.GetStream();
                var read = stream.Read(buffer, 0, buffer.Length);
                if (read <= 0)
                {
                    client.Close();
                    return;
                }

                var key = Encoding.UTF8.GetString(buffer, 0, read).Trim();
                if (string.IsNullOrWhiteSpace(key))
                {
                    client.Close();
                    return;
                }

                if (string.Equals(key, WildcardPushKey, StringComparison.OrdinalIgnoreCase) ||
                    string.Equals(key, "__all__", StringComparison.OrdinalIgnoreCase))
                {
                    lock (wildcardLock_)
                    {
                        wildcardSubscribers_.Add(client);
                    }
                    return;
                }

                var list = subscribers_.GetOrAdd(key, _ => new List<TcpClient>());
                lock (list)
                {
                    list.Add(client);
                }
            }
            catch
            {
                try
                {
                    client.Close();
                }
                catch
                {
                }
            }
        }

        private void PollLoop()
        {
            while (running_)
            {
                Thread.Sleep(5);
                if (sessionResolver_ == null || endpoints_.Count == 0)
                {
                    continue;
                }

                var now = DateTime.UtcNow;
                var grouped = endpoints_.Values
                    .GroupBy(endpoint => endpoint.SessionId, StringComparer.OrdinalIgnoreCase)
                    .ToList();

                Parallel.ForEach(
                    grouped,
                    new ParallelOptions { MaxDegreeOfParallelism = Math.Max(1, Environment.ProcessorCount) },
                    group =>
                    {
                        var session = sessionResolver_(group.Key);
                        if (session == null)
                        {
                            return;
                        }

                        var changes = EndpointPollEngine.PollSession(session, group.ToList(), now);
                        if (changes.Count == 0)
                        {
                            return;
                        }

                        PublishChanges(changes);
                    });
            }
        }

        private void PublishChanges(IList<EndpointPollEngine.EndpointChange> changes)
        {
            if (changes.Count == 0)
            {
                return;
            }

            if (changes.Count == 1)
            {
                PublishSingle(changes[0]);
                return;
            }

            var payload = JsonConvert.SerializeObject(new
            {
                batch = changes.Select(change => new
                {
                    endpointId = change.EndpointId,
                    value = change.Value
                }),
                ts = DateTime.UtcNow.ToString("o")
            }) + "\n";
            var bytes = Encoding.UTF8.GetBytes(payload);
            PublishBytesToWildcard(bytes);

            var byKey = changes.GroupBy(change => change.PushKey ?? change.EndpointId, StringComparer.OrdinalIgnoreCase);
            foreach (var group in byKey)
            {
                if (group.Count() == 1)
                {
                    PublishSingle(group.First());
                    continue;
                }

                PublishBytesToKey(
                    group.Key,
                    JsonConvert.SerializeObject(new
                    {
                        batch = group.Select(change => new
                        {
                            endpointId = change.EndpointId,
                            value = change.Value
                        }),
                        ts = DateTime.UtcNow.ToString("o")
                    }) + "\n");
            }
        }

        private void PublishSingle(EndpointPollEngine.EndpointChange change)
        {
            var payload = JsonConvert.SerializeObject(new
            {
                endpointId = change.EndpointId,
                value = change.Value,
                ts = DateTime.UtcNow.ToString("o")
            }) + "\n";
            var bytes = Encoding.UTF8.GetBytes(payload);
            PublishBytesToWildcard(bytes);
            PublishBytesToKey(change.PushKey ?? change.EndpointId, payload);
        }

        private void PublishBytesToWildcard(byte[] bytes)
        {
            lock (wildcardLock_)
            {
                WriteToClients(wildcardSubscribers_, bytes);
            }
        }

        private void PublishBytesToKey(string pushKey, string payload)
        {
            PublishBytesToKey(pushKey, Encoding.UTF8.GetBytes(payload));
        }

        private void PublishBytesToKey(string pushKey, byte[] bytes)
        {
            List<TcpClient> clients;
            if (!subscribers_.TryGetValue(pushKey, out clients))
            {
                return;
            }

            lock (clients)
            {
                WriteToClients(clients, bytes);
            }
        }

        private static void WriteToClients(List<TcpClient> clients, byte[] bytes)
        {
            for (var i = clients.Count - 1; i >= 0; --i)
            {
                var client = clients[i];
                try
                {
                    client.GetStream().Write(bytes, 0, bytes.Length);
                }
                catch
                {
                    clients.RemoveAt(i);
                    try
                    {
                        client.Close();
                    }
                    catch
                    {
                    }
                }
            }
        }
    }
}
