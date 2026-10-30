using System;
using System.Text;
using System.Threading;
using Newtonsoft.Json;
using Newtonsoft.Json.Linq;

namespace RobotCommGateway
{
    /// <summary>
    /// RPC 服务端，基于 nng rep0。
    ///
    /// 换掉原来手写的 TcpListener + 换行分帧：req/rep 自带请求响应配对与消息边界，
    /// 少一层自己维护的粘包拆包逻辑，也顺带覆盖了「回调要返回值」这类 pull 语义。
    /// rep0 严格交替收发，因此单线程循环即可，不需要每连接一个线程。
    /// </summary>
    internal sealed class RpcServer
    {
        private readonly string url_;
        private readonly Func<JObject, string> handler_;
        private NngInterop.NngSocket socket_;
        private bool socketOpen_;
        private Thread serveThread_;
        private volatile bool running_;

        public RpcServer(string url, Func<JObject, string> handler)
        {
            url_ = url;
            handler_ = handler;
        }

        public void Start()
        {
            var rv = NngInterop.nng_rep0_open(out socket_);
            if (rv != 0)
            {
                throw new InvalidOperationException("nng_rep0_open failed: " + NngInterop.StrError(rv));
            }
            socketOpen_ = true;

            // 收包超时让循环有机会看到停止标志，而不是死等在 nng_recv 里。
            NngInterop.nng_socket_set_ms(socket_, NngInterop.OptRecvTimeout, 200);
            NngInterop.nng_socket_set_ms(socket_, NngInterop.OptSendTimeout, 3000);

            rv = NngInterop.nng_listen(socket_, url_, IntPtr.Zero, 0);
            if (rv != 0)
            {
                NngInterop.nng_close(socket_);
                socketOpen_ = false;
                throw new InvalidOperationException(
                    "nng_listen(" + url_ + ") failed: " + NngInterop.StrError(rv));
            }

            running_ = true;
            serveThread_ = new Thread(ServeLoop)
            {
                IsBackground = true,
                Name = "RobotCommGateway.Rpc"
            };
            serveThread_.Start();
        }

        public void Stop()
        {
            running_ = false;
            if (serveThread_ != null)
            {
                serveThread_.Join(2000);
                serveThread_ = null;
            }
            if (socketOpen_)
            {
                NngInterop.nng_close(socket_);
                socketOpen_ = false;
            }
        }

        private void ServeLoop()
        {
            while (running_)
            {
                IntPtr buffer;
                UIntPtr size;
                var rv = NngInterop.nng_recv(socket_, out buffer, out size, NngInterop.FlagAlloc);
                if (rv == NngInterop.ErrTimedOut)
                {
                    continue;
                }
                if (rv != 0)
                {
                    if (!running_ || rv == NngInterop.ErrClosed)
                    {
                        break;
                    }
                    continue;
                }

                string request;
                try
                {
                    request = NngInterop.TakeString(buffer, size);
                }
                finally
                {
                    NngInterop.nng_free(buffer, size);
                }

                // rep0 必须对每个请求回一条，否则套接字会卡在等待应答的状态。
                var response = ProcessLine(request.Trim());
                var bytes = Encoding.UTF8.GetBytes(response);
                NngInterop.nng_send(socket_, bytes, new UIntPtr((uint)bytes.Length), 0);
            }
        }

        private string ProcessLine(string line)
        {
            try
            {
                if (line.Length == 0)
                {
                    return Fail("empty request");
                }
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
