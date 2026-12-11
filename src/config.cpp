// 配置文件读取：带 # / // 行注释的类 JSON 文本。只做这一件事，不依赖任何第三方 JSON 库。
#include "config.h"

#include <unistd.h>

#include <cerrno>
#include <climits>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>

#include "common.h"

namespace nxis {

namespace {

// 配置文件里的一个值
struct Value {
    enum class Type { String, Number, Array };
    Type type = Type::String;
    std::string text;                // String
    long long number = 0;            // Number
    std::vector<std::string> items;  // Array
    int line = 0;                    // 所在行号，报错时用
};

bool isSpace(char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n'; }

class Parser {
public:
    explicit Parser(std::string text) : text_(std::move(text)) {
        // 跳过 UTF-8 BOM（Windows 记事本等工具保存时会加上）
        if (text_.compare(0, 3, "\xEF\xBB\xBF") == 0) pos_ = 3;
    }

    bool parse(std::map<std::string, Value>& out, std::string& err) {
        skipSpaceAndComments();
        if (peek() == '{') get();
        for (;;) {
            skipSpaceAndComments();
            if (eof()) {
                // 没有写右花括号也接受：只要内容本身是完整的
                break;
            }
            if (peek() == '}') {
                get();
                break;
            }
            if (peek() != '"') return fail("expected a \"key\"", err);

            const int keyLine = line_;
            std::string key;
            if (!parseString(key, err)) return false;
            if (out.count(key)) {
                errorLine_ = keyLine;
                return fail("duplicate key '" + key + "'", err);
            }

            skipSpaceAndComments();
            if (peek() != ':') return fail("expected ':' after key '" + key + "'", err);
            get();
            skipSpaceAndComments();
            if (eof()) return fail("missing value for key '" + key + "'", err);

            Value v;
            v.line = line_;
            switch (peek()) {
                case '"':
                    v.type = Value::Type::String;
                    if (!parseString(v.text, err)) return false;
                    break;
                case '[':
                    v.type = Value::Type::Array;
                    if (!parseArray(v.items, err)) return false;
                    break;
                default:
                    if (!parseBare(v, err)) return false;
                    break;
            }
            out[key] = v;

            skipSpaceAndComments();
            if (peek() == ',') get();  // 逗号可选：只靠换行分隔也接受
        }

        skipSpaceAndComments();
        if (!eof()) return fail("unexpected text after the end of the configuration", err);
        return true;
    }

private:
    bool eof() const { return pos_ >= text_.size(); }
    char peek() const { return pos_ < text_.size() ? text_[pos_] : '\0'; }
    char get() {
        if (pos_ >= text_.size()) return '\0';
        const char c = text_[pos_++];
        if (c == '\n') ++line_;
        return c;
    }

    void skipSpaceAndComments() {
        for (;;) {
            while (!eof() && isSpace(peek())) get();
            if (peek() == '#' || (peek() == '/' && pos_ + 1 < text_.size() && text_[pos_ + 1] == '/')) {
                while (!eof() && peek() != '\n') get();
                continue;
            }
            return;
        }
    }

    bool fail(const std::string& what, std::string& err) {
        if (err.empty()) err = std::to_string(errorLine_ ? errorLine_ : line_) + ": " + what;
        return false;
    }

    bool parseString(std::string& out, std::string& err) {
        get();  // 开头的引号
        out.clear();
        for (;;) {
            if (eof()) return fail("unterminated string", err);
            const char c = get();
            if (c == '"') return true;
            if (c == '\n') return fail("unterminated string", err);
            if (c != '\\') {
                out += c;
                continue;
            }
            if (eof()) return fail("unterminated string", err);
            switch (get()) {
                case '"': out += '"'; break;
                case '\\': out += '\\'; break;
                case 'n': out += '\n'; break;
                case 't': out += '\t'; break;
                case 'r': out += '\r'; break;
                default: return fail("unsupported escape sequence in string", err);
            }
        }
    }

    bool parseBare(Value& v, std::string& err) {
        // 不带引号的记号：整数，或者裸字符串（例如 auto）
        const size_t start = pos_;
        while (!eof()) {
            const char c = peek();
            if (isSpace(c) || c == ',' || c == '}' || c == ']' || c == '#' || c == '"') break;
            if (c == '/' && pos_ + 1 < text_.size() && text_[pos_ + 1] == '/') break;
            get();
        }
        const std::string token = text_.substr(start, pos_ - start);
        if (token.empty()) return fail("missing value", err);

        const char* first = token.c_str();
        char* end = nullptr;
        errno = 0;
        const long long n = std::strtoll(first, &end, 10);
        const bool numeric = end != first && *end == '\0';
        if (numeric && errno == ERANGE) return fail("number out of range: " + token, err);
        if (numeric) {
            v.type = Value::Type::Number;
            v.number = n;
        } else {
            v.type = Value::Type::String;
            v.text = token;
        }
        return true;
    }

    bool parseArray(std::vector<std::string>& out, std::string& err) {
        get();  // '['
        for (;;) {
            skipSpaceAndComments();
            if (eof()) return fail("unterminated array", err);
            if (peek() == ']') {
                get();
                return true;
            }
            if (peek() != '"') return fail("arrays may only contain strings", err);
            std::string item;
            if (!parseString(item, err)) return false;
            out.push_back(item);
            skipSpaceAndComments();
            if (peek() == ',') get();
        }
    }

    std::string text_;
    size_t pos_ = 0;
    int line_ = 1;
    int errorLine_ = 0;  // 非 0 时优先用它作为报错行号（发现重复键时行号已经往前走了）
};

std::string at(const std::string& path, const Value& v) { return path + ":" + std::to_string(v.line) + ": "; }
std::string at(const std::string& path, const std::string& key) { return path + ": " + key + ": "; }

// 读取一个字符串键。不存在时保持 out 不变。
bool readString(const std::string& path, const std::map<std::string, Value>& kv, const std::string& key,
                std::string& out, std::string& err) {
    const auto it = kv.find(key);
    if (it == kv.end()) return true;
    if (it->second.type != Value::Type::String) {
        err = at(path, it->second) + "expected a string";
        return false;
    }
    out = it->second.text;
    return true;
}

// 读取一个整数键并做范围校验。不存在时保持 out 不变。
bool readInt(const std::string& path, const std::map<std::string, Value>& kv, const std::string& key, long long minV,
             long long maxV, int& out, std::string& err) {
    const auto it = kv.find(key);
    if (it == kv.end()) return true;
    if (it->second.type != Value::Type::Number) {
        err = at(path, it->second) + "expected an integer";
        return false;
    }
    if (it->second.number < minV || it->second.number > maxV) {
        err = at(path, it->second) + "must be within " + std::to_string(minV) + ".." + std::to_string(maxV);
        return false;
    }
    out = static_cast<int>(it->second.number);
    return true;
}

// 宽/高：2..8192 且为偶数（输出 JPEG 为 4:2:0，色度平面要求宽高都是偶数）
bool readSize(const std::string& path, const std::map<std::string, Value>& kv, const std::string& key, int& out,
              std::string& err) {
    const int before = out;
    if (!readInt(path, kv, key, 2, 8192, out, err)) return false;
    if (out != before && (out & 1)) {
        err = at(path, kv.at(key)) + "must be an even number";
        return false;
    }
    return true;
}

bool readCamera(const std::string& path, const std::map<std::string, Value>& kv, const std::string& prefix,
                CameraSettings& cam, std::string& err) {
    if (!readString(path, kv, prefix + "_camera_type", cam.type, err)) return false;
    if (!readString(path, kv, prefix + "_camera", cam.device, err)) return false;
    if (!readSize(path, kv, prefix + "_camera_width", cam.width, err)) return false;
    if (!readSize(path, kv, prefix + "_camera_height", cam.height, err)) return false;
    if (!readInt(path, kv, prefix + "_camera_fps", 1, 1000, cam.fps, err)) return false;
    if (!readSize(path, kv, prefix + "_camera_depth_width", cam.depthWidth, err)) return false;
    if (!readSize(path, kv, prefix + "_camera_depth_height", cam.depthHeight, err)) return false;
    if (!readInt(path, kv, prefix + "_camera_depth_fps", 1, 1000, cam.depthFps, err)) return false;

    if (cam.type != "usb" && cam.type != "realsense") {
        err = at(path, prefix + "_camera_type") + "must be \"usb\" or \"realsense\", got \"" + cam.type + "\"";
        return false;
    }
    if (cam.device.empty()) {
        err = at(path, prefix + "_camera") +
              (cam.type == "realsense" ? "must be the serial number of the RealSense camera" : "must be a device node");
        return false;
    }
    return true;
}

bool isKnownKey(const std::string& k) {
    static const char* const kCameraPrefixes[] = {"head_camera", "left_camera", "right_camera"};
    static const char* const kCameraSuffixes[] = {"",        "_type",         "_width",         "_height",
                                                  "_fps",     "_depth_width", "_depth_height", "_depth_fps"};
    for (const char* prefix : kCameraPrefixes) {
        for (const char* suffix : kCameraSuffixes) {
            if (k == std::string(prefix) + suffix) return true;
        }
    }
    return k == "target" || k == "port" || k == "fps" || k == "depth_output_fps" ||
           k == "jpeg_quality" || k == "depth_zstd_level" || k == "stale_ms" || k == "stats_interval";
}

// 去掉 target 末尾可选的 ":端口"
std::string targetHost(const std::string& spec) {
    const size_t colon = spec.rfind(':');
    return colon == std::string::npos ? spec : spec.substr(0, colon);
}

}  // namespace

bool loadConfig(const std::string& path, AppConfig& cfg, std::string& err) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        err = path + ": cannot open (" + errnoString(errno) + ")";
        return false;
    }
    std::ostringstream ss;
    ss << in.rdbuf();

    std::map<std::string, Value> kv;
    {
        std::string parseErr;
        Parser parser(ss.str());
        if (!parser.parse(kv, parseErr)) {
            err = path + ":" + parseErr;
            return false;
        }
    }

    // ---- 已知键之外的内容只警告，不算错误（多出来的键可能只是写给别的程序看的）----
    for (const auto& e : kv) {
        if (!isKnownKey(e.first)) {
            NXIS_LOGW("%s:%d: unknown key \"%s\" ignored", path.c_str(), e.second.line, e.first.c_str());
        }
    }

    // ---- 网络 ----
    {
        const auto it = kv.find("target");
        if (it != kv.end()) {
            std::vector<std::string> targets;
            if (it->second.type == Value::Type::Array) {
                targets = it->second.items;
            } else if (it->second.type == Value::Type::String) {
                targets.push_back(it->second.text);
            } else {
                err = at(path, it->second) + "expected a string or an array of strings";
                return false;
            }
            for (const std::string& t : targets) {
                if (t.empty()) {
                    err = at(path, it->second) + "target must not be empty";
                    return false;
                }
            }
            if (targets.empty()) {
                err = at(path, it->second) + "target must not be an empty array";
                return false;
            }
            cfg.targets = targets;
        }
        // 内置的默认广播目标一定在本机直连网段上，可以禁止经过默认路由转发出去；
        // 其它目标可能是需要路由的单播/组播地址，必须允许经过路由。
        cfg.targetsOnLinkOnly = true;
        for (const std::string& t : cfg.targets) {
            if (targetHost(t) != "192.168.123.255") cfg.targetsOnLinkOnly = false;
        }

        int port = cfg.port;
        if (!readInt(path, kv, "port", 1, 65535, port, err)) return false;
        cfg.port = static_cast<uint16_t>(port);
    }

    // ---- 输出 ----
    if (!readInt(path, kv, "fps", 0, 1000, cfg.fps, err)) return false;
    if (!readInt(path, kv, "depth_output_fps", 0, 1000, cfg.depthOutputFps, err)) return false;
    if (!readInt(path, kv, "jpeg_quality", 1, 100, cfg.jpegQuality, err)) return false;
    if (!readInt(path, kv, "depth_zstd_level", 0, 5, cfg.depthZstdLevel, err)) return false;
    if (!readInt(path, kv, "stale_ms", 1, 60000, cfg.staleMs, err)) return false;
    if (!readInt(path, kv, "stats_interval", 0, 86400, cfg.statsIntervalSec, err)) return false;

    // ---- 相机 ----
    if (!readCamera(path, kv, "head", cfg.head, err)) return false;
    if (!readCamera(path, kv, "left", cfg.left, err)) return false;
    if (!readCamera(path, kv, "right", cfg.right, err)) return false;
    if (cfg.head.type != "usb") {
        err = at(path, "head_camera_type") + "must be \"usb\" (the head camera is a stereo USB camera)";
        return false;
    }

    return true;
}

std::string findConfigPath() {
    const char* const kDefault = "configs/camera.config";
    if (access(kDefault, F_OK) == 0) return kDefault;

    // 可执行文件所在目录的上一级（例如从 build/ 里启动）
    char exe[PATH_MAX];
    const ssize_t n = readlink("/proc/self/exe", exe, sizeof(exe) - 1);
    if (n > 0) {
        exe[n] = '\0';
        std::string dir(exe);
        const size_t slash = dir.find_last_of('/');
        if (slash != std::string::npos) {
            dir.resize(slash);
            const std::string candidate = dir + "/../configs/camera.config";
            if (access(candidate.c_str(), F_OK) == 0) return candidate;
        }
    }
    return kDefault;
}

}  // namespace nxis
