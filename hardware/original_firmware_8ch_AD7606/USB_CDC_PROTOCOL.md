# USB CDC waveform and recognition protocol

The USB Device connector sends AIN1 waveforms and corn-kernel recognition
statistics over CDC ACM. All multi-byte fields use little-endian byte order.

## Transport

- Fixed packet length: 274 bytes
- Sync bytes: `A5 5A`
- Protocol version: `01`
- Sample rate: 40,000 samples/s
- CRC: CRC-16/CCITT-FALSE over bytes 0 through 271
- CRC polynomial `0x1021`, initial value `0xFFFF`, no reflection, no final XOR
- The serial baud selection is ignored by USB CDC; `115200` is acceptable in VISA

## Common header and trailer

| Offset | Size | Type | Meaning |
| --- | ---: | --- | --- |
| 0 | 2 | bytes | Sync `A5 5A` |
| 2 | 1 | U8 | Packet type: waveform `01`, status `02` |
| 3 | 1 | U8 | Protocol version `01` |
| 4 | 4 | U32 | Sequence number for this packet type |
| 8 | 2 | U16 | Sample rate, `40000` |
| 10 | 2 | U16 | Waveform sample count or status record count |
| 12 | 4 | U32 | Cumulative acquisition/queue error count |
| 272 | 2 | U16 | CRC-16/CCITT-FALSE |

## Type `01`: waveform packet

The type `01` format remains compatible with the previous LabVIEW reader.
One packet contains 64 samples, covering 1.6 ms.

| Offset | Size | Type | Meaning |
| --- | ---: | --- | --- |
| 16 | 256 | 64 x pair | Alternating raw AIN1 mV and filtered AIN1 mV as I16 |

Use `dt = 1 / sample_rate = 25 us` for both waveforms.

## Type `02`: recognition status packet

A status packet is attempted every 100 ms. The latest event details remain in
the packet until another event is recognized.

| Offset | Size | Type | Meaning |
| --- | ---: | --- | --- |
| 16 | 4 | U32 | Latest recognized event sequence; zero before the first event |
| 20 | 4 | U32 | Latest event peak sample index |
| 24 | 4 | U32 | Cumulative predicted kernel count since MCU reset |
| 28 | 2 | U16 | Predicted kernels in the immediately preceding one-second window |
| 30 | 1 | U8 | Latest class: `0` cob, `1` kernel, `2` unknown |
| 31 | 1 | U8 | Flags: bit0 model valid, bit1 ADC window clipped |
| 32 | 4 | F32 | Linear SVM score; `>= 0.5` kernel, `0...0.5` low confidence, `< 0` non-kernel |
| 36 | 4 | F32 | 1-2 kHz energy ratio |
| 40 | 4 | F32 | 2-4 kHz energy ratio |
| 44 | 4 | F32 | Spectral centroid in kHz |
| 48 | 4 | F32 | 85 percent rolloff frequency in kHz |
| 52 | 4 | F32 | Crest factor |
| 56 | 4 | F32 | Active duration in ms |
| 60 | 4 | U32 | Model version, currently `0x20260814` |
| 64 | 4 | U32 | Cumulative recognition event drops |
| 68 | 204 | bytes | Reserved, currently zero |

## LabVIEW receive rules

1. Disable the VISA termination character and keep VISA Open/Close outside the loop.
2. Append reads to a byte-array shift register and search for `A5 5A`.
3. Wait for 274 bytes and verify the CRC before accepting a frame.
4. Branch on byte 2. Decode type `01` as waveform data and type `02` as status.
5. Do not decode a type `02` payload as 64 waveform pairs.
6. Update waveform charts from type `01`; update count indicators from type `02`.
7. Treat the count as a classifier output. It must be checked against manually
   labelled mixed-material tests before it is used as the final loss count.

Only events classified as kernels increment the cumulative kernel count and
the one-second kernel rate. The threshold is a research baseline and must be
calibrated with labelled tests in the installed sensor setup.
