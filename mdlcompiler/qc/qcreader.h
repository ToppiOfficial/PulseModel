// qcreader.h - the .qc loader's state: the token stream, includes, variables and macros, over the shared state.

#ifndef PULSEMODEL_QCREADER_H
#define PULSEMODEL_QCREADER_H

#include <cctype>
#include <filesystem>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include "common/api.h"
#include "qc/qcloader.h"
#include "script/scriptstate.h"

namespace pulse::loader {
namespace detail {

struct Token {
    std::string text;
    int line = 0;
    bool quoted = false; // came from "..." - so a quoted "loop" is a filename
    // the text came out of a $name$ expansion (a variable or a macro
    // parameter). Only conditions care: an expanded operand is a literal value,
    // never the name of another variable to look up.
    bool expanded = false;
    bool expression = false; // a $definevariable "( ... )" value, parens included
    int apiSource = -1;
    int column = 0; // 0-based byte offset in its line, for bare words
};

struct QcReader;
// Resolves any $include or conditional ($if/$switch) at the read cursor in place,
// so both are transparent at any nesting depth - a handler reading its own braced
// body gets them resolved too. Defined under the helpers it needs.
void ResolveDirectives(QcReader& c);

struct QcReader : ScriptState {
    explicit QcReader(cm::CompileInput& input) : ScriptState(input) {}

    fs::path scriptDir; // root script's directory
    std::vector<std::string> apiSources;
    const ScriptFiles* unsaved = nullptr;
    std::string rootFile; // `file` for the root script; an $include changes `file` and `curDir`, not this
    std::vector<Token> toks;
    size_t pos = 0;
    std::vector<std::string> includeStack; // cycle guard, LIFO with includeFrames
    // one open $include region: pos>=endPos restores file/curDir and pops the
    // cycle-guard entry. endPos is an absolute index, kept live by SpliceAt.
    struct IncludeFrame { size_t endPos; std::string savedFile; fs::path savedDir; };
    std::vector<IncludeFrame> includeFrames;
    std::vector<Token> options;   // option words of the running command, see MarkOption
    bool resolvingInclude = false; // reentrancy guard for ResolveIncludes
    // set while a block is captured raw ($if/$switch branch, macro or cmdlist
    // body): a $include there is stored verbatim and resolved when executed, not
    // during capture.
    bool rawCollect = false;
    std::vector<fs::path> includeDirs; // $addincludesearchdir
    // -includesearchdir: searched only after the script's own dirs, so a script command always wins.
    std::vector<fs::path> launchIncludeDirs;
    std::map<std::string, std::vector<Token>> cmdlists; // $cmdlist name -> body tokens
    std::map<std::string, std::vector<Token>> lodCmdlists; // $lodcmdlist, keyed lowercased
    std::map<std::string, std::vector<Token>> rendermeshCmdlists; // $rendermeshcmdlist, keyed lowercased
    struct Variable {
        std::string text;
        std::vector<Token> tokens;
        bool list = false;
    };
    std::map<std::string, Variable> variables; // case-sensitive, shared across $include
    struct Macro {
        std::vector<std::string> params;
        std::map<std::string, std::string> defaults;
        std::vector<Token> body;
    };
    std::map<std::string, Macro> macros; // keyed lowercased
    int macroExpansions = 0; // runaway-recursion guard
    std::vector<std::string> lockedVars; // -defvar names; locked against $definevariable
    bool scriptBreak = false; // $break, sticky through every $include parent

    float defaultFps = 30.0f;
    float defaultMotionRollback = 0.3f; // seed for a new anim's motionrollback
    bool lcaseSequences = false;
    std::vector<std::string> allowedActivities; // $allowactivityname, exact-case
    bool unlockDefineBones = false;

    // Insert tokens at `at`, keeping open include-region boundaries in sync so
    // a macro/conditional/include splice inside an included file cannot desync
    // the frame that restores curDir/file when its region ends.
    void SpliceAt(size_t at, const std::vector<Token>& src) {
        toks.insert(toks.begin() + at, src.begin(), src.end());
        for (IncludeFrame& f : includeFrames)
            if (f.endPos > at)
                f.endPos += src.size();
    }

    bool Eof() { ResolveDirectives(*this); return abortErr || pos >= toks.size(); }
    const Token& Cur() { ResolveDirectives(*this); return toks[pos]; }

    // True when -defvar owns this variable name (case-sensitive, like the
    // variable table itself).
    bool IsLockedVar(const std::string& name) const {
        for (const std::string& v : lockedVars)
            if (v == name)
                return true;
        return false;
    }

    // Analyze: the token at `at` is an option word of the running command, so it can be told
    // apart from values. Sent when the command ends; DropOption undoes a mark that turned out a value.
    void MarkOption(size_t at) {
        if (!keepGoing || at >= toks.size()) return;
        const Token& t = toks[at];
        if (t.quoted || t.expanded || t.apiSource < 0 || t.text.empty()) return;
        const unsigned char first = static_cast<unsigned char>(t.text[0]);
        const bool negated = first == '-' && t.text.size() > 1 &&
            std::isalpha(static_cast<unsigned char>(t.text[1]));
        if (std::isalpha(first) || first == '_' || negated)
            options.push_back(t);
    }
    void MarkOption() { MarkOption(pos - 1); }
    void DropOption(const Token& t) {
        if (!options.empty() && options.back().line == t.line && options.back().column == t.column)
            options.pop_back();
    }

    // A failed command's last option word may be the one it rejected, so that one is left out.
    void ReportOptions(bool succeeded) {
        if (!succeeded && !options.empty()) options.pop_back();
        for (const Token& t : options)
            pulse::api::Record("option", "{\"file\":" + pulse::api::String(apiSources[static_cast<size_t>(t.apiSource)]) +
                ",\"line\":" + std::to_string(t.line) + ",\"column\":" + std::to_string(t.column) +
                ",\"text\":" + pulse::api::String(t.text) + "}");
        options.clear();
    }

    // Next token, or null at end of file.
    const Token* Next() { return Eof() ? nullptr : &toks[pos++]; }

    // True when the next token starts a new command (or the file ended) - the
    // terminator for an unbraced option list.
    bool AtCommand() { return Eof() || (!Cur().quoted && Cur().text[0] == '$'); }

    // A required value token. Rejects a following $command so a missing
    // argument reports itself instead of eating the next line.
    bool Want(const char* what, const Token& cmd, std::string& value) {
        if (AtCommand())
            return Fail(cmd.line, cmd.text + " expects " + what);
        value = toks[pos++].text;
        return true;
    }

    bool WantFloat(const char* what, const Token& cmd, float& value) {
        std::string s;
        if (!Want(what, cmd, s))
            return false;
        try {
            size_t used = 0;
            const float v = std::stof(s, &used);
            if (used != s.size())
                throw std::invalid_argument("trailing characters");
            value = v;
        } catch (const std::exception&) {
            return Fail(cmd.line, cmd.text + " expects " + what + ", got \"" + s + "\"");
        }
        return true;
    }

    // A required word from a fixed set, such as a mode name.
    bool WantOption(const char* what, const Token& cmd, std::string& value) {
        if (!Want(what, cmd, value)) return false;
        MarkOption();
        return true;
    }

    bool WantInt(const char* what, const Token& cmd, int& value) {
        std::string s;
        if (!Want(what, cmd, s))
            return false;
        try {
            size_t used = 0;
            const int v = std::stoi(s, &used);
            if (used != s.size())
                throw std::invalid_argument("trailing characters");
            value = v;
        } catch (const std::exception&) {
            return Fail(cmd.line, cmd.text + " expects " + what + ", got \"" + s + "\"");
        }
        return true;
    }

    // Like WantInt but any token starting with "." (".", "..", ...) is the
    // unset placeholder -> -1 (the ikrule `range` frame markers).
    bool WantFrame(const char* what, const Token& cmd, int& value) {
        std::string s;
        if (!Want(what, cmd, s))
            return false;
        if (!s.empty() && s[0] == '.') { value = -1; return true; }
        try {
            size_t used = 0;
            const int v = std::stoi(s, &used);
            if (used != s.size())
                throw std::invalid_argument("trailing characters");
            value = v;
        } catch (const std::exception&) {
            return Fail(cmd.line, cmd.text + " expects " + what + ", got \"" + s + "\"");
        }
        return true;
    }

    // True when the next token parses cleanly as a base-10 integer - used for
    // studiomdl's optional trailing activity weight.
    bool NextIsInt() {
        if (Eof() || Cur().quoted) return false;
        const std::string& s = Cur().text;
        try {
            size_t used = 0;
            (void)std::stoi(s, &used);
            return used == s.size();
        } catch (const std::exception&) {
            return false;
        }
    }
};

} // namespace detail
} // namespace pulse::loader

#endif // PULSEMODEL_QCREADER_H
