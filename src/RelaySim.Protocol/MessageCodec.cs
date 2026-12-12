using System.Text;
using System.Text.Json;
using System.Text.Json.Serialization;

namespace RelaySim.Protocol;

/// <summary>JSON (UTF-8) encoding of protocol messages.</summary>
public static class MessageCodec
{
    public const int MaxDatagramBytes = 8192;

    public static readonly JsonSerializerOptions Options = new()
    {
        PropertyNamingPolicy = JsonNamingPolicy.SnakeCaseLower,
        DefaultIgnoreCondition = JsonIgnoreCondition.WhenWritingNull,
        AllowOutOfOrderMetadataProperties = true, // "type" need not be the first field
        NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals,
    };

    public static double NowUnixMs() => (DateTime.UtcNow - DateTime.UnixEpoch).TotalMilliseconds;

    public static byte[] Encode(Message m) => JsonSerializer.SerializeToUtf8Bytes(m, Options);

    public static string EncodeString(Message m) => Encoding.UTF8.GetString(Encode(m));

    /// <summary>Returns null for malformed or unknown datagrams instead of throwing.</summary>
    public static Message? TryDecode(ReadOnlySpan<byte> data, out string? error)
    {
        try
        {
            error = null;
            return JsonSerializer.Deserialize<Message>(data, Options);
        }
        catch (Exception ex) when (ex is JsonException or NotSupportedException)
        {
            error = ex.Message;
            return null;
        }
    }
}
