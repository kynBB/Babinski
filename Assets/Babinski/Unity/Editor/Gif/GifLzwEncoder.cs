using System;
using System.IO;

namespace Babinski.Unity.Editor.Gif
{
    /// <summary>
    /// GIF89a 準拠の可変長 LZW エンコーダ（Minimum Code Size = 8固定、Clear=256 / EOI=257 / 最大 12bit）。
    /// スタンプ付きオープンアドレスハッシュ表と固定サブブロックバッファを再利用し、フレーム間の辞書割当をゼロに抑える。
    /// </summary>
    public sealed class GifLzwEncoder
    {
        public const byte MinCodeSize = 8;
        public const int ClearCode = 256;
        public const int EoiCode = 257;
        public const int MaxTableSize = 4096;
        private const int InitialNextCode = 258;
        private const int InitialCodeSize = 9;
        private const int MaxCodeSize = 12;
        private const int HashTableSize = 8197;
        private const int MaxSubBlockBytes = 255;

        private readonly int[] _hashKeys = new int[HashTableSize];
        private readonly short[] _hashValues = new short[HashTableSize];
        private readonly int[] _hashStamps = new int[HashTableSize];
        private int _currentStamp = 1;

        private readonly byte[] _subBlock = new byte[MaxSubBlockBytes];
        private int _subBlockLength;
        private uint _bitBuffer;
        private int _bitCount;

        /// <summary>
        /// 指定範囲の 8bit パレットインデックス配列を GIF89a LZW Image Data（Minimum Code Size + Data Sub-blocks + Terminator 0x00）として書き出す。
        /// </summary>
        public void Encode(Stream output, byte[] indices, int offset, int length)
        {
            if (output == null) throw new ArgumentNullException(nameof(output));
            if (indices == null) throw new ArgumentNullException(nameof(indices));
            if (offset < 0 || length < 0 || offset + length > indices.Length)
            {
                throw new ArgumentOutOfRangeException(nameof(length), "Invalid index buffer slice.");
            }

            output.WriteByte(MinCodeSize);

            _subBlockLength = 0;
            _bitBuffer = 0;
            _bitCount = 0;

            ResetDictionary();
            int nextCode = InitialNextCode;
            int codeSize = InitialCodeSize;

            WriteCode(output, ClearCode, codeSize);

            if (length == 0)
            {
                WriteCode(output, EoiCode, codeSize);
                FlushBitsAndSubBlocks(output);
                return;
            }

            int prefix = indices[offset];
            int end = offset + length;

            for (int i = offset + 1; i < end; i++)
            {
                byte k = indices[i];
                int key = (prefix << 8) | k;

                int slot = FindSlot(key);
                if (_hashStamps[slot] == _currentStamp)
                {
                    prefix = _hashValues[slot];
                    continue;
                }

                WriteCode(output, prefix, codeSize);

                if (nextCode < MaxTableSize)
                {
                    _hashKeys[slot] = key;
                    _hashValues[slot] = (short)nextCode;
                    _hashStamps[slot] = _currentStamp;
                    nextCode++;

                    // GIF89a 仕様: エンコーダはデコーダより 1 コード先行して挿入するため、
                    // nextCode が (1 << codeSize) を超えた時点でビット幅を 1 拡張する。
                    if (nextCode > (1 << codeSize) && codeSize < MaxCodeSize)
                    {
                        codeSize++;
                    }
                }
                else
                {
                    WriteCode(output, ClearCode, codeSize);
                    ResetDictionary();
                    nextCode = InitialNextCode;
                    codeSize = InitialCodeSize;
                }

                prefix = k;
            }

            WriteCode(output, prefix, codeSize);
            WriteCode(output, EoiCode, codeSize);
            FlushBitsAndSubBlocks(output);
        }

        private void ResetDictionary()
        {
            if (_currentStamp == int.MaxValue)
            {
                Array.Clear(_hashStamps, 0, _hashStamps.Length);
                _currentStamp = 1;
            }
            else
            {
                _currentStamp++;
            }
        }

        private int FindSlot(int key)
        {
            int slot = (int)((uint)(key * 2654435761u) % HashTableSize);
            while (_hashStamps[slot] == _currentStamp && _hashKeys[slot] != key)
            {
                slot++;
                if (slot == HashTableSize)
                {
                    slot = 0;
                }
            }

            return slot;
        }

        private void WriteCode(Stream output, int code, int codeSize)
        {
            _bitBuffer |= (uint)code << _bitCount;
            _bitCount += codeSize;

            while (_bitCount >= 8)
            {
                PushSubBlockByte(output, (byte)(_bitBuffer & 0xFF));
                _bitBuffer >>= 8;
                _bitCount -= 8;
            }
        }

        private void FlushBitsAndSubBlocks(Stream output)
        {
            if (_bitCount > 0)
            {
                PushSubBlockByte(output, (byte)(_bitBuffer & 0xFF));
                _bitBuffer = 0;
                _bitCount = 0;
            }

            FlushSubBlock(output);
            output.WriteByte(0x00); // Block Terminator
        }

        private void PushSubBlockByte(Stream output, byte b)
        {
            _subBlock[_subBlockLength++] = b;
            if (_subBlockLength == MaxSubBlockBytes)
            {
                FlushSubBlock(output);
            }
        }

        private void FlushSubBlock(Stream output)
        {
            if (_subBlockLength <= 0)
            {
                return;
            }

            output.WriteByte((byte)_subBlockLength);
            output.Write(_subBlock, 0, _subBlockLength);
            _subBlockLength = 0;
        }
    }
}
