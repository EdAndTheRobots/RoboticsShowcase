using System;
using System.Collections.Concurrent;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using Unity.Collections;
using UnityEngine;

namespace RoboticsShowcase.Ros
{
    /// <summary>
    /// A private line for camera frames: one TCP connection to the frame_bridge node in the
    /// ROS 2 container. Raw video is 260 MB a second, and on the shared ROS connection it
    /// would leave every joint command queueing behind a picture.
    ///
    /// Each message is: topic, type and payload, each with its length in front. The payload is
    /// a finished ROS 2 message (CDR), which the other end publishes without looking inside.
    /// </summary>
    public sealed class FrameLink : IDisposable
    {
        struct Item { public byte[] Head, Body; }

        readonly string host;
        readonly int port, frames;
        readonly bool lossless;
        readonly BlockingCollection<Item> queue = new();
        readonly ConcurrentBag<byte[]> pool = new();
        readonly SemaphoreSlim free;
        readonly CancellationTokenSource stop = new();
        volatile TcpClient client;
        volatile bool connected;
        long dropped;

        public bool Connected => connected;
        /// Messages accepted but not yet sent.
        public int Waiting => frames - free.CurrentCount;
        public long Dropped => Interlocked.Read(ref dropped);

        /// `frames`: how many may be waiting to go. Beyond that a live link drops the new one;
        /// a lossless link makes Unity wait, which is fine when simulated time is waiting too.
        public FrameLink(string host, int port, int frames, bool lossless)
        {
            this.host = host;
            this.port = port;
            this.frames = frames;
            this.lossless = lossless;
            free = new SemaphoreSlim(frames);
            new Thread(Run) { IsBackground = true, Name = "FrameLink" }.Start();
        }

        /// `cdrHead` is the message up to its pixel data; `pixels` is the rest (may be empty).
        public bool Send(string topic, string type, byte[] cdrHead, NativeArray<byte> pixels)
        {
            if (!connected) return false;
            if (!free.Wait(lossless ? 5000 : 0))
            {
                Interlocked.Increment(ref dropped);
                return false;
            }
            byte[] body = null;
            if (pixels.Length > 0)
            {
                if (!pool.TryTake(out body) || body.Length != pixels.Length) body = new byte[pixels.Length];
                pixels.CopyTo(body);
            }
            queue.Add(new Item { Head = Frame(topic, type, cdrHead, pixels.Length), Body = body });
            return true;
        }

        static byte[] Frame(string topic, string type, byte[] cdrHead, int pixelBytes)
        {
            byte[] t = Encoding.UTF8.GetBytes(topic), y = Encoding.UTF8.GetBytes(type);
            var head = new byte[12 + t.Length + y.Length + cdrHead.Length];
            int at = 0;
            void Int(int v) { BitConverter.TryWriteBytes(head.AsSpan(at), v); at += 4; }
            void Bytes(byte[] b) { b.CopyTo(head, at); at += b.Length; }
            Int(t.Length); Bytes(t);
            Int(y.Length); Bytes(y);
            Int(cdrHead.Length + pixelBytes); Bytes(cdrHead);
            return head;
        }

        void Run()
        {
            while (!stop.IsCancellationRequested)
            {
                try
                {
                    using var c = client = new TcpClient { NoDelay = true, SendBufferSize = 4 << 20 };
                    c.Connect(host, port);
                    var stream = c.GetStream();
                    connected = true;
                    foreach (var item in queue.GetConsumingEnumerable(stop.Token))
                    {
                        try
                        {
                            stream.Write(item.Head, 0, item.Head.Length);
                            if (item.Body != null) stream.Write(item.Body, 0, item.Body.Length);
                        }
                        finally { Recycle(item); }
                    }
                }
                catch (OperationCanceledException) { }
                catch (ObjectDisposedException) { }
                catch (Exception e) when (e is SocketException or System.IO.IOException)
                {
                    if (connected) Debug.Log($"[RoboticsShowcase] camera link lost: {e.Message}");
                }
                connected = false;
                while (queue.TryTake(out var lost)) Recycle(lost);
                stop.Token.WaitHandle.WaitOne(1000);   // then try again
            }
        }

        void Recycle(Item item)
        {
            if (item.Body != null) pool.Add(item.Body);
            free.Release();
        }

        public void Dispose()
        {
            stop.Cancel();
            client?.Close();
        }
    }
}
