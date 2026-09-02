using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using Newtonsoft.Json;

namespace RobotCommGateway
{
    /// <summary>
    /// 点值推送端，基于 nng pub0。
    ///
    /// 换掉原来手写的 TcpListener + 订阅键 + 逐客户端写入：pub/sub 自带订阅者管理、
    /// 消息边界与断连清理，网关不再需要维护客户端列表，也不必自己做换行分帧。
    /// 订阅过滤交给订阅端的前缀（消费方统一订阅空前缀），因此这里只发一路全量流。
    /// </summary>
    internal sealed class PushPublisher
    {
        private readonly string url_;
        private readonly ConcurrentDictionary<string, GatewayHost.EndpointState> endpoints_;

        private NngInterop.NngSocket socket_;
        private bool socketOpen_;
        private Thread pollThread_;
        private volatile bool running_;
        private Func<string, DeviceSession> sessionResolver_;

        public PushPublisher(
            string url,
            ConcurrentDictionary<string, GatewayHost.EndpointState> endpoints)
        {
            url_ = url;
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
            var rv = NngInterop.nng_pub0_open(out socket_);
            if (rv != 0)
            {
                throw new InvalidOperationException("nng_pub0_open failed: " + NngInterop.StrError(rv));
            }
            socketOpen_ = true;

            rv = NngInterop.nng_listen(socket_, url_, IntPtr.Zero, 0);
            if (rv != 0)
            {
                NngInterop.nng_close(socket_);
                socketOpen_ = false;
                throw new InvalidOperationException(
                    "nng_listen(" + url_ + ") failed: " + NngInterop.StrError(rv));
            }

            running_ = true;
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
            if (pollThread_ != null)
            {
                pollThread_.Join(2000);
                pollThread_ = null;
            }
            if (socketOpen_)
            {
                NngInterop.nng_close(socket_);
                socketOpen_ = false;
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

            // 一次扫描的全部变化打成一帧：消费端按批取空，帧数越少消费端唤醒次数越少。
            var payload = JsonConvert.SerializeObject(new
            {
                batch = changes.Select(change => new
                {
                    endpointId = change.EndpointId,
                    value = change.Value
                }),
                ts = DateTime.UtcNow.ToString("o")
            });
            Publish(payload);
        }

        private void Publish(string payload)
        {
            if (!socketOpen_)
            {
                return;
            }
            var bytes = Encoding.UTF8.GetBytes(payload);
            // 非阻塞：pub 语义下没有订阅者就丢弃，绝不能让扫描环卡在网络上。
            NngInterop.nng_send(socket_, bytes, new UIntPtr((uint)bytes.Length), NngInterop.FlagNonBlock);
        }
    }
}
