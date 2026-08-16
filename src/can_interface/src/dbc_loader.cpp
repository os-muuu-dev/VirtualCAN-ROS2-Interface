#include "can_interface/dbc_loader.h"

#include <fstream>
#include <regex>
#include <stdexcept>
#include <string>
#include <utility>

namespace can_interface
{

namespace {

std::string trim_left(const std::string& value)
{
    const auto first = value.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) {
        return {};
    }
    return value.substr(first);
}

bool starts_with_token(const std::string& value, const std::string& token)
{
    return value.rfind(token, 0) == 0 &&
        (value.size() == token.size() ||
         value[token.size()] == ' ' ||
         value[token.size()] == '\t');
}

std::runtime_error parse_error(
    const std::string& dbc_path,
    size_t line_number,
    const std::string& message)
{
    return std::runtime_error(
        "DbcLoader: malformed DBC file " + dbc_path +
        " at line " + std::to_string(line_number) +
        " (" + message + ")");
}

MessageDef parse_message_line(
    const std::string& line,
    const std::string& dbc_path,
    size_t line_number)
{
    static const std::regex message_regex(
        R"(^\s*BO_\s+([0-9]+)\s+([^:\s]+)\s*:\s*([0-9]+)\s+\S+.*$)");

    std::smatch match;
    if (!std::regex_match(line, match, message_regex)) {
        throw parse_error(dbc_path, line_number, "invalid BO_ message line");
    }

    MessageDef msg_def;
    try {
        msg_def.id = std::stoull(match[1].str());
        msg_def.name = match[2].str();
        msg_def.dlc = static_cast<uint32_t>(std::stoul(match[3].str()));
    } catch (const std::exception& ex) {
        throw parse_error(
            dbc_path,
            line_number,
            std::string("invalid BO_ numeric value: ") + ex.what());
    }

    return msg_def;
}

SignalDef parse_signal_line(
    const std::string& line,
    const std::string& dbc_path,
    size_t line_number)
{
    static const std::regex signal_regex(
        R"DBC(^\s*SG_\s+(\S+)(?:\s+\S+)?\s*:\s*([0-9]+)\|([0-9]+)@([01])([+-])\s*\(\s*([^,\s]+)\s*,\s*([^\)\s]+)\s*\)\s*\[\s*([^\|\s]+)\s*\|\s*([^\]\s]+)\s*\]\s*"([^"]*)".*$)DBC");

    std::smatch match;
    if (!std::regex_match(line, match, signal_regex)) {
        throw parse_error(dbc_path, line_number, "invalid SG_ signal line");
    }

    SignalDef sig_def;
    try {
        sig_def.name = match[1].str();
        sig_def.start_bit = static_cast<uint32_t>(std::stoul(match[2].str()));
        sig_def.length = static_cast<uint32_t>(std::stoul(match[3].str()));
        sig_def.is_big_endian = (match[4].str() == "0");
        sig_def.is_signed = (match[5].str() == "-");
        sig_def.factor = std::stod(match[6].str());
        sig_def.offset = std::stod(match[7].str());
        sig_def.minimum = std::stod(match[8].str());
        sig_def.maximum = std::stod(match[9].str());
        sig_def.unit = match[10].str();
    } catch (const std::exception& ex) {
        throw parse_error(
            dbc_path,
            line_number,
            std::string("invalid SG_ numeric value: ") + ex.what());
    }

    return sig_def;
}

}  // anonymous namespace

std::unique_ptr<DbcNetwork> DbcLoader::load(const std::string& dbc_path)
{
    std::ifstream ifs(dbc_path);
    if (!ifs.is_open()) {
        throw std::runtime_error("DbcLoader: failed to open DBC file: " + dbc_path);
    }

    auto network = std::make_unique<DbcNetwork>();
    network->dbc_path = dbc_path;

    MessageDef current_msg;
    bool has_current_msg = false;

    std::string line;
    size_t line_number = 0;
    while (std::getline(ifs, line)) {
        ++line_number;

        // CRLF(\r\n) 로 저장된 DBC 대응.
        // BO_/SG_ 정규식은 ".*$" 로 끝나는데, ECMAScript 정규식에서 '.' 은
        // \r 을 line terminator 로 보아 매칭하지 못한다. 줄 끝에 \r 이 남아
        // 있으면 regex_match 가 전부 실패하므로 여기서 제거한다.
        while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) {
            line.pop_back();
        }

        const auto trimmed = trim_left(line);

        if (starts_with_token(trimmed, "BO_")) {
            current_msg = parse_message_line(line, dbc_path, line_number);
            has_current_msg = true;
            network->messages[current_msg.id] = current_msg;
            continue;
        }

        if (starts_with_token(trimmed, "SG_")) {
            if (!has_current_msg) {
                throw parse_error(
                    dbc_path,
                    line_number,
                    "SG_ signal line appears before any BO_ message line");
            }

            auto sig_def = parse_signal_line(line, dbc_path, line_number);
            network->messages[current_msg.id].signals.push_back(std::move(sig_def));
        }
    }

    return network;
}

}  // namespace can_interface
