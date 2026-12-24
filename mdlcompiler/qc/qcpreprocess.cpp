// qcpreprocess.cpp - tokenizing, $include, search dirs, variables, macros and conditionals.

#include "qc/qccommands.h"

#include <cassert>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include "common/api.h"
#include "common/dependencies.h"
#include "common/diagnostic.h"
#include "pathcompat.h"
#include "script/sourcefiles.h"
#include "strcompat.h"

namespace pulse::loader::detail {

// ---------------------------------------------------------------------------
// Tokenizer
// ---------------------------------------------------------------------------

// keyvalues1 lexing: whitespace-separated words, "quoted strings", `//` `;` `#`
// line comments (the latter two only at a token start, and `;` also ends a word,
// as stock does), `/* */` blocks, and braces as standalone tokens.
// `path` is the file's absolute path for diagnostics; `file` names it in err.
bool Tokenize(const std::string& s, const std::string& file, const std::string& path,
              std::vector<Token>& out, std::string* err) {
    int line = 1;
    size_t i = 0;
    bool variableList = false;
    while (i < s.size()) {
        const char c = s[i];
        if (c == '\n') {
            line++;
            i++;
            continue;
        }
        if (std::isspace(static_cast<unsigned char>(c))) {
            i++;
            continue;
        }
        if (c == ';' || c == '#' || (c == '/' && i + 1 < s.size() && s[i + 1] == '/')) {
            while (i < s.size() && s[i] != '\n')
                i++;
            continue;
        }
        if (c == '/' && i + 1 < s.size() && s[i + 1] == '*') {
            i += 2;
            while (i + 1 < s.size() && !(s[i] == '*' && s[i + 1] == '/')) {
                if (s[i] == '\n')
                    line++;
                i++;
            }
            i = i + 1 < s.size() ? i + 2 : s.size();
            continue;
        }
        if (c == '[' && !variableList && out.size() >= 2) {
            const Token& directive = out[out.size() - 2];
            variableList = !directive.quoted &&
                (_stricmp(directive.text.c_str(), "$definevariable") == 0 ||
                 _stricmp(directive.text.c_str(), "$redefinevariable") == 0);
        }
        if (variableList && (c == '[' || c == ']')) {
            out.push_back({std::string(1, c), line, false});
            variableList = c != ']';
            i++;
            continue;
        }
        if (c == '(' && (variableList || (out.size() >= 2 && !out[out.size() - 2].quoted &&
            (_stricmp(out[out.size() - 2].text.c_str(), "$definevariable") == 0 ||
             _stricmp(out[out.size() - 2].text.c_str(), "$redefinevariable") == 0)))) {
            Token t;
            t.line = line;
            t.expression = true;
            int depth = 0;
            while (i < s.size()) {
                const char d = s[i++];
                if (d == '\n') line++;
                t.text.push_back(d);
                if (d == '(') depth++;
                else if (d == ')' && --depth == 0) break;
            }
            if (depth != 0) {
                if (!err) return false;
                *err = file + "(" + std::to_string(t.line) + "): unterminated \"(\" expression";
                pulse::diag::NoteFailure(*err, {path, t.line}, "unterminated \"(\" expression");
                return false;
            }
            out.push_back(std::move(t));
            continue;
        }
        if (c == '"') {
            Token t;
            t.line = line;
            t.quoted = true;
            i++;
            while (i < s.size() && s[i] != '"') {
                if (s[i] == '\n')
                    line++;
                t.text.push_back(s[i++]);
            }
            if (i >= s.size()) {
                if (!err) return false;
                *err = file + "(" + std::to_string(t.line) + "): unterminated string";
                pulse::diag::NoteFailure(*err, {path, t.line}, "unterminated string");
                return false;
            }
            i++; // closing quote
            out.push_back(std::move(t));
            continue;
        }
        if (c == '{' || c == '}') {
            out.push_back({std::string(1, c), line, false});
            i++;
            continue;
        }
        Token t;
        t.line = line;
        const size_t lineEnd = i ? s.rfind('\n', i - 1) : std::string::npos;
        t.column = static_cast<int>(lineEnd == std::string::npos ? i : i - lineEnd - 1);
        bool inVarRef = false; // between the $ pair of $name[i]$, where [ ] are the index
        while (i < s.size()) {
            const char d = s[i];
            if (d == '$') inVarRef = !inVarRef;
            if (std::isspace(static_cast<unsigned char>(d)) || d == '{' || d == '}' ||
                d == '"' || d == ';' || (variableList && !inVarRef && (d == '[' || d == ']')) ||
                (d == '/' && i + 1 < s.size() && (s[i + 1] == '/' || s[i + 1] == '*')))
                break;
            t.text.push_back(d);
            i++;
        }
        out.push_back(std::move(t));
    }
    return true;
}

// editors on Windows add one unasked
void StripUtf8Bom(std::string& text) {
    if (text.size() >= 3 && static_cast<unsigned char>(text[0]) == 0xEF &&
        static_cast<unsigned char>(text[1]) == 0xBB &&
        static_cast<unsigned char>(text[2]) == 0xBF)
        text.erase(0, 3);
}

static std::string UnsavedKey(const fs::path& path) {
    std::error_code ec;
    const fs::path full = fs::absolute(path, ec);
    const std::string key = (ec ? path : full).lexically_normal().make_preferred().string();
#ifdef _WIN32
    return Lower(key);
#else
    return key;
#endif
}

// The caller's unsaved text for `path`, or null to read the saved file.
const std::string* UnsavedText(const QcReader& c, const fs::path& path) {
    if (!c.unsaved) return nullptr;

    const std::string key = UnsavedKey(path);
    for (const auto& [file, text] : *c.unsaved)
        if (UnsavedKey(pulse::FilePath(file)) == key) return &text;
    return nullptr;
}

// $pushd <dir> / $popd select the primary directory for source files.
// Relative pushes nest under the current directory. Popping the root is a no-op.
bool CmdPushD(QcReader& c, const Token& cmd) {
    std::string dir;
    if (!c.Want("a directory", cmd, dir))
        return false;
    const fs::path path = pulse::FilePath(dir);
    const fs::path next = path.is_absolute() ? path : c.sourceDirStack.back() / path;
    c.sourceDirStack.push_back(next.lexically_normal().make_preferred());
    return true;
}

bool CmdPopD(QcReader& c, const Token&) {
    if (c.sourceDirStack.size() > 1)
        c.sourceDirStack.pop_back();
    return true;
}

// $addsearchdir <dir>. A fallback directory for SOURCE files - the .dmx/.smd a $rendermesh or
// $animation names, and $proceduralbones' .vrd. Registration order, searched after the current
// $pushd directory, so only dirs registered ABOVE a reference can serve it. A relative dir is
// relative to the ROOT script, the same rule the source paths it serves follow (stock joins
// cddir[0] here for exactly that reason).
//
// This is NOT $addincludesearchdir - source files and $include scripts keep
// separate lists. -filesearchdir is searched after this list.
bool CmdAddSearchDir(QcReader& c, const Token& cmd) {
    std::string dir;
    if (!c.Want("a directory", cmd, dir))
        return false;
    const fs::path path = pulse::FilePath(dir);
    const fs::path p = path.is_absolute() ? path : c.scriptDir / path;
    c.searchDirs.push_back(p.lexically_normal().make_preferred());
    return true;
}

// $addincludesearchdir <dir>  (scriplib's AddIncludeDir; -includesearchdir is
// the launch-line form, searched after this list). Registers a fallback directory for $include; the
// list is searched in registration order, so only dirs registered ABOVE an
// $include can serve it. A relative dir is relative to the file registering it,
// the same rule the $include path itself follows, and is resolved here so the
// entry means one place no matter who reads it later.
bool CmdAddIncludeSearchDir(QcReader& c, const Token& cmd) {
    std::string dir;
    if (!c.Want("a directory", cmd, dir))
        return false;
    const fs::path path = pulse::FilePath(dir);
    const fs::path p = path.is_absolute() ? path : c.curDir / path;
    c.includeDirs.push_back(p.lexically_normal().make_preferred());
    return true;
}

// $break [<message>]. Stops reading the script here: everything below is ignored, in this file and
// in every parent that $included it, but the model still compiles from what was read so far. The
// flag is sticky because each RunCommands level would otherwise carry on at its own next token.
bool CmdBreak(QcReader& c, const Token& cmd) {
    if (!c.AtCommand()) {
        const Token& msg = c.toks[c.pos++];
        std::printf("$break: %s (%s line %d)\n", msg.text.c_str(), c.file.c_str(),
                    cmd.line);
    } else {
        std::printf("$break: %s line %d - rest of the script not read\n",
                    c.file.c_str(), cmd.line);
    }
    c.scriptBreak = true;
    return true;
}

// $print <message>. Writes the message to the console and carries on.
bool CmdPrint(QcReader& c, const Token& cmd) {
    if (c.AtCommand())
        return c.Fail(cmd.line, "$print needs a message");
    std::printf("%s\n", c.toks[c.pos++].text.c_str());
    return true;
}

// $assert [<message>]. The hard counterpart to $break: reaching this line is a
// compile error, so a $if branch a script never meant to take can say so.
bool CmdAssert(QcReader& c, const Token& cmd) {
    if (!c.AtCommand())
        return c.Fail(cmd.line, "$assert: " + c.toks[c.pos++].text);
    return c.Fail(cmd.line, "$assert failed");
}

// $qcassert <boneexists|importboneexists> <bone> [source] <true|false>
bool CmdQcAssert(QcReader& c, const Token& cmd) {
    std::string type, bone;
    if (!c.WantOption("boneexists or importboneexists", cmd, type) ||
        !c.Want("a bone name", cmd, bone))
        return false;

    bool actual = false;
    std::string line = "QC Assert: " + type + " " + bone;
    if (_stricmp(type.c_str(), "boneexists") == 0) {
        std::string file;
        if (!c.Want("a source filename", cmd, file))
            return false;
        line += " " + file;
        file = WithSourceExtension(c, file);
        source::Source* src = LoadSource(c, file, cmd.line);
        if (!src)
            return false;
        actual = std::any_of(src->localBone.begin(), src->localBone.end(),
                             [&](const source::LocalBone& b) {
                                 return _stricmp(b.name.c_str(), bone.c_str()) == 0;
                             });
    } else if (_stricmp(type.c_str(), "importboneexists") == 0) {
        actual = std::any_of(c.in.importbones.begin(), c.in.importbones.end(),
                             [&](const cm::ImportBone& b) {
                                 return _stricmp(b.name.c_str(), bone.c_str()) == 0;
                             });
    } else {
        return c.Fail(cmd.line, "$qcassert: unknown assertion type \"" + type + "\"");
    }

    std::string expectedText;
    if (!c.WantOption("true or false", cmd, expectedText))
        return false;
    bool expected = false;
    if (_stricmp(expectedText.c_str(), "true") == 0)
        expected = true;
    else if (_stricmp(expectedText.c_str(), "false") != 0)
        return c.Fail(cmd.line, "$qcassert expects true or false, got \"" + expectedText + "\"");

    line += " " + expectedText + " RESULT: ";
    if (actual != expected)
        return c.Fail(cmd.line, line + "[Fail]");
    std::printf("%s[Success]\n", line.c_str());
    return true;
}

// ---------------------------------------------------------------------------
// Script preprocessing - $definevariable / $redefinevariable / $definemacro
// ---------------------------------------------------------------------------

// A "$name$" reference starting at s[i] (s[i] is '$'): the index of the closing '$', or npos when
// this is a plain word like $modelname. Mirrors stock studiomdl scriplib's ExpandVariableToken -
// the scan stops at whitespace, so only a closed, non-empty pair counts and a $command never looks
// like a reference.
static size_t VarRefEnd(const std::string& s, size_t i) {
    size_t j = i + 1;
    while (j < s.size() && static_cast<unsigned char>(s[j]) > 32 && s[j] != '$')
        j++;
    return (j < s.size() && s[j] == '$' && j > i + 1) ? j : std::string::npos;
}

enum class VarLookup { Found, Unknown, BadIndex };

// "name" or "name[i]" - the latter is a list's 0-based element as a scalar.
// Unknown means the name is undefined; BadIndex fills err.
static VarLookup FindVar(const QcReader& c, const std::string& ref, QcReader::Variable& out, std::string& err) {
    const size_t open = ref.find('[');
    const auto it = c.variables.find(ref.substr(0, open));
    if (it == c.variables.end())
        return VarLookup::Unknown;
    if (open == std::string::npos) {
        out = it->second;
        return VarLookup::Found;
    }
    const std::string name = ref.substr(0, open);
    const std::string index = ref.substr(open + 1, ref.size() - open - 2);
    if (ref.back() != ']' || index.empty() ||
        index.find_first_not_of("0123456789") != std::string::npos) {
        err = "bad index in \"$" + ref + "$\" - expected $" + name + "[<number>]$";
        return VarLookup::BadIndex;
    }
    if (!it->second.list) {
        err = "\"$" + name + "$\" is not a list, so \"$" + ref + "$\" cannot index it";
        return VarLookup::BadIndex;
    }
    const size_t n = it->second.tokens.size();
    const size_t at = index.size() > 9 ? n : std::stoul(index);
    if (at >= n) {
        err = "index " + index + " is out of range for \"$" + name + "$\" (" +
              std::to_string(n) + " element" + (n == 1 ? "" : "s") + ", from 0)";
        return VarLookup::BadIndex;
    }
    out = {it->second.tokens[at].text, {it->second.tokens[at]}, false};
    return VarLookup::Found;
}

// Rewrite every $name$ / $name[i]$ in a token to its $definevariable value.
static bool ExpandVars(QcReader& c, Token& t) {
    if (t.text.find('$') == std::string::npos)
        return true;
    std::string out;
    for (size_t i = 0; i < t.text.size();) {
        const size_t e = t.text[i] == '$' ? VarRefEnd(t.text, i) : std::string::npos;
        if (e == std::string::npos) {
            out.push_back(t.text[i++]);
            continue;
        }
        const std::string name = t.text.substr(i + 1, e - i - 1);
        QcReader::Variable var;
        std::string err;
        const VarLookup found = FindVar(c, name, var, err);
        if (found == VarLookup::BadIndex)
            return c.Fail(t.line, err);
        if (found == VarLookup::Unknown)
            return c.Fail(t.line, "unknown variable \"$" + name + "$\" - no "
                                  "$definevariable for it above this line");
        out += var.text;
        i = e + 1;
        t.expanded = true;
    }
    t.text = std::move(out);
    return true;
}

// Only a whole, unquoted reference expands into separate list arguments.
static bool ExpandVarTokens(QcReader& c, const Token& token, std::vector<Token>& out) {
    if (!token.quoted && !token.text.empty() && token.text[0] == '$' &&
        VarRefEnd(token.text, 0) == token.text.size() - 1) {
        const auto it = c.variables.find(token.text.substr(1, token.text.size() - 2));
        if (it != c.variables.end() && it->second.list) {
            for (Token value : it->second.tokens) {
                value.line = token.line;
                value.apiSource = token.apiSource;
                value.expanded = true;
                out.push_back(std::move(value));
            }
            return true;
        }
    }

    Token value = token;
    if (!ExpandVars(c, value)) return false;

    out.push_back(std::move(value));
    return true;
}

// $include "file.qci" [localdir] [optional]   (scriplib's
// AttemptConditionalInclude; its nofallbackdir flag is `localdir` here, its
// iffileexist flag is `optional`). Splices the file's tokens in where the
// $include stands, so it is transparent at any depth - top level or inside a
// braced body - exactly like stock's streaming GetToken. Flags are read only on
// the $include's own line; a token on a later line is content, not a flag.
//
//   localdir   only look at the primary location, skip the search dirs
//   optional   found nowhere = do nothing, instead of an error
//
// The path is relative to the file the $include is written in, then to the root
// script's directory, then to each $addincludesearchdir dir. Everything else in
// an included file - source filenames, $proceduralbones - stays relative to the
// ROOT script's directory, matching how stock keeps cddir pinned to the top.
static bool SpliceInclude(QcReader& c) {
    if (!ExpandCommandVars(c)) return false;

    const Token cmd = c.toks[c.pos]; // the $include token
    size_t p = c.pos + 1;
    if (p >= c.toks.size() || (!c.toks[p].quoted && c.toks[p].text[0] == '$'))
        return c.Fail(cmd.line, "$include expects a script path");

    Token pathTok = c.toks[p++];
    if (!pathTok.expanded && !ExpandVars(c, pathTok))
        return false;
    const std::string rel = pathTok.text;

    bool localDir = false, optional = false;
    while (p < c.toks.size() && !c.toks[p].quoted && c.toks[p].line == cmd.line &&
           c.toks[p].text[0] != '$' && c.toks[p].text != "{" && c.toks[p].text != "}") {
        const std::string& o = c.toks[p].text;
        if (_stricmp(o.c_str(), "localdir") == 0)
            localDir = true;
        else if (_stricmp(o.c_str(), "optional") == 0)
            optional = true;
        else
            return c.Fail(c.toks[p].line, "$include: unknown parameter \"" + o +
                                          "\" - localdir, optional");
        p++;
    }
    const size_t directiveEnd = p; // [c.pos, directiveEnd) is the $include to drop

    // primary location first, then the search dirs in registration order. An
    // absolute path is itself and nothing else.
    const fs::path relPath = pulse::FilePath(rel);
    std::vector<fs::path> tries;
    if (relPath.is_absolute()) {
        tries.push_back(relPath);
    } else {
        tries.push_back(c.curDir / relPath);
        // stock resolves every $include against the root script's dir, so a
        // nested one often carries the whole path down from there
        if (c.curDir != c.scriptDir)
            tries.push_back(c.scriptDir / relPath);
        if (!localDir)
            for (const fs::path& dir : c.includeDirs) {
                tries.push_back(dir / relPath);
                if (relPath.has_parent_path()) tries.push_back(dir / relPath.filename());
            }
    }

    if (!relPath.is_absolute() && !localDir) {
        for (const fs::path& dir : c.launchIncludeDirs) {
            tries.push_back(dir / relPath);
            if (relPath.has_parent_path()) tries.push_back(dir / relPath.filename());
        }
    }

    fs::path full;
    for (fs::path& t : tries) {
        t = t.lexically_normal().make_preferred();
        std::error_code fec;
        if (fs::is_regular_file(t, fec) || UnsavedText(c, t)) {
            full = t;
            break;
        }
    }
    if (full.empty()) {
        c.toks.erase(c.toks.begin() + c.pos, c.toks.begin() + directiveEnd);
        for (QcReader::IncludeFrame& f : c.includeFrames)
            if (f.endPos > c.pos)
                f.endPos -= (directiveEnd - c.pos);
        if (optional)
            return true;
        FailMissing(c, cmd.line, "$include: cannot find \"" + rel + "\"", tries,
                    pulse::dependencies::Kind::Include);
        return c.keepGoing; // the directive is gone, so reading can carry on past it
    }

    std::error_code ec;
    const fs::path canon = fs::weakly_canonical(full, ec);
    const std::string key = ec ? full.string() : canon.string();
    for (const std::string& open : c.includeStack)
        if (_stricmp(open.c_str(), key.c_str()) == 0)
            return c.Fail(cmd.line, "$include: \"" + rel +
                                    "\" is already open - circular include");

    const std::string* unsavedText = UnsavedText(c, full);
    pulse::dependencies::Note(full.string(), pulse::dependencies::Kind::Include, unsavedText);
    std::string text;
    if (unsavedText) {
        text = *unsavedText;
    } else {
        std::ifstream f(full, std::ios::binary);
        if (!f)
            return c.Fail(cmd.line, "$include: cannot open \"" + full.string() + "\"");
        std::ostringstream buf;
        buf << f.rdbuf();
        text = buf.str();
    }
    StripUtf8Bom(text);

    std::printf("$include: Including %s...\n", full.string().c_str());

    const std::string name = full.filename().string();
    std::vector<Token> toks;
    const auto sourcePath = pulse::Utf8(fs::absolute(full).lexically_normal());
    if (!Tokenize(text, name, sourcePath, toks, c.err))
        return false;
    if (pulse::api::Active()) {
        const auto source = static_cast<int>(c.apiSources.size());
        c.apiSources.push_back(sourcePath);
        for (auto& token : toks) token.apiSource = source;
    }

    // drop the $include directive, splice the file in its place, and open a
    // frame so pos crossing its end restores file/curDir and the cycle guard.
    c.toks.erase(c.toks.begin() + c.pos, c.toks.begin() + directiveEnd);
    for (QcReader::IncludeFrame& fr : c.includeFrames)
        if (fr.endPos > c.pos)
            fr.endPos -= (directiveEnd - c.pos);
    const size_t at = c.pos;
    c.SpliceAt(at, toks); // extends any enclosing frame over the new content
    c.includeFrames.push_back({at + toks.size(), c.file, c.curDir});
    c.includeStack.push_back(key);
    c.file = name;
    c.curDir = full.parent_path();
    return true;
}

// Runs the conditional whose command token sits at the cursor, splicing the
// winning branch in place. Returns false only when nothing matched.
static bool ResolveConditionalHere(QcReader& c) {
    const char* t = c.toks[c.pos].text.c_str();
    bool (*fn)(QcReader&, const Token&) =
        _stricmp(t, "$if") == 0       ? CmdIf     :
        _stricmp(t, "$ifdef") == 0    ? CmdIfdef  :
        _stricmp(t, "$ifndef") == 0   ? CmdIfndef :
        _stricmp(t, "$switch") == 0   ? CmdSwitch : nullptr;
    if (!fn)
        return false;
    const Token cmd = c.toks[c.pos]; // copy; the handler consumes from c.pos
    c.pos++;
    if (!fn(c, cmd))
        c.abortErr = true; // the handler's Fail already recorded the message
    return true;
}

void ResolveDirectives(QcReader& c) {
    if (c.resolvingInclude || c.abortErr || c.rawCollect)
        return;
    c.resolvingInclude = true;
    auto popFinished = [&] {
        while (!c.includeFrames.empty() && c.pos >= c.includeFrames.back().endPos) {
            c.file = c.includeFrames.back().savedFile;
            c.curDir = c.includeFrames.back().savedDir;
            c.includeStack.pop_back();
            c.includeFrames.pop_back();
        }
    };
    popFinished();
    while (c.pos < c.toks.size() && !c.abortErr && !c.toks[c.pos].quoted) {
        if (_stricmp(c.toks[c.pos].text.c_str(), "$include") == 0) {
            if (!SpliceInclude(c)) { c.abortErr = true; break; }
        } else if (!ResolveConditionalHere(c)) {
            break;
        }
        popFinished(); // an empty include/branch leaves pos at its own end
    }
    c.resolvingInclude = false;
}

// True when the token holds at least one closed $name$ reference.
static bool HasVarRef(const std::string& s) {
    for (size_t i = s.find('$'); i != std::string::npos; i = s.find('$', i + 1))
        if (VarRefEnd(s, i) != std::string::npos)
            return true;
    return false;
}

// The same walk against a macro's parameters. An unmatched $name$ is left
// exactly as written so the variable pass gets a shot at it next.
static void SubstMacroParams(Token& t, const std::vector<std::string>& params,
                      const std::vector<std::string>& args) {
    if (t.text.find('$') == std::string::npos)
        return;
    std::string out;
    for (size_t i = 0; i < t.text.size();) {
        const size_t e = t.text[i] == '$' ? VarRefEnd(t.text, i) : std::string::npos;
        if (e == std::string::npos) {
            out.push_back(t.text[i++]);
            continue;
        }
        const std::string name = t.text.substr(i + 1, e - i - 1);
        size_t p = 0;
        for (; p < params.size(); p++)
            if (_stricmp(params[p].c_str(), name.c_str()) == 0)
                break;
        if (p == params.size()) {
            out.append(t.text, i, e - i + 1); // not a parameter - leave it
        } else {
            out += args[p];
            t.expanded = true;
        }
        i = e + 1;
    }
    t.text = std::move(out);
}

// One past the last token the command at c.pos will read: the next $command at
// brace depth 0, so a braced body's inner $commands ($hbox, $physicsshape, ...)
// stay inside the run. A $name$ token is a variable reference, not a command.
size_t CommandExtent(const QcReader& c) {
    int depth = 0;
    size_t i = c.pos + 1;
    for (; i < c.toks.size(); i++) {
        const Token& t = c.toks[i];
        if (t.quoted || t.text.empty())
            continue;
        if (t.text == "{")
            depth++;
        else if (t.text == "}") {
            if (depth > 0)
                depth--;
        } else if (depth == 0 && t.text[0] == '$' &&
                 VarRefEnd(t.text, 0) == std::string::npos)
            break;
    }
    return i;
}

// Expand per command so redefinitions take effect where written.
// Variable definitions, macros and conditionals expand in their own handlers.
bool ExpandCommandVars(QcReader& c) {
    const char* cmd = c.toks[c.pos].text.c_str();
    if (_stricmp(cmd, "$definemacro") == 0 || _stricmp(cmd, "$if") == 0 ||
        _stricmp(cmd, "$ifdef") == 0 || _stricmp(cmd, "$ifndef") == 0 ||
        _stricmp(cmd, "$switch") == 0 || _stricmp(cmd, "$definevariable") == 0 ||
        _stricmp(cmd, "$redefinevariable") == 0)
        return true;

    size_t end = CommandExtent(c);
    for (size_t i = c.pos; i < end;) {
        if (c.toks[i].text.find('$') == std::string::npos) {
            i++;
            continue;
        }

        std::vector<Token> values;
        if (!ExpandVarTokens(c, c.toks[i], values)) return false;

        if (values.size() == 1) {
            c.toks[i++] = std::move(values.front());
            continue;
        }
        if (i == c.pos)
            return c.Fail(c.toks[i].line, "a variable list cannot replace a command name");

        c.SpliceAt(i, values);
        const size_t removed = i + values.size();
        c.toks.erase(c.toks.begin() + removed);
        for (QcReader::IncludeFrame& frame : c.includeFrames)
            if (frame.endPos > removed) frame.endPos--;

        end = end - 1 + values.size();
        i += values.size();
    }
    return true;
}

// A -defvar name keeps its launch value - overriding the script is the point of
// the switch. Says so on stdout rather than changing a value behind the author's
// back, and is the one place a variable command does not hard-error.
static bool PinnedByDefVar(QcReader& c, const Token& cmd, const std::string& name) {
    if (!c.IsLockedVar(name))
        return false;
    std::printf("%s(%d): %s \"%s\" ignored - pinned to \"%s\" by -defvar\n",
                c.file.c_str(), cmd.line, cmd.text.c_str(), name.c_str(),
                c.variables[name].text.c_str());
    return true;
}

static bool CondNumeric(const std::string& s);

// "( ... )" arithmetic: + - * / with precedence, unary sign, nested parens.
// A $name$ operand must hold a single number; anything else is an error.
struct ArithEval {
    QcReader& c;
    const Token& cmd;
    const std::string& s;
    size_t i = 0;
    bool ok = true;

    double Stop(const std::string& msg) {
        if (ok) c.Fail(cmd.line, cmd.text + ": " + msg + " in " + s);
        ok = false;
        return 0.0;
    }
    char Peek() {
        while (i < s.size() && std::isspace(static_cast<unsigned char>(s[i]))) i++;
        return i < s.size() ? s[i] : '\0';
    }

    double Number() {
        const size_t start = i;
        while (i < s.size() && (std::isdigit(static_cast<unsigned char>(s[i])) || s[i] == '.'))
            i++;
        const std::string text = s.substr(start, i - start);
        if (!CondNumeric(text)) return Stop("\"" + text + "\" is not a number");
        return std::strtod(text.c_str(), nullptr);
    }

    double Variable() {
        const size_t e = VarRefEnd(s, i);
        if (e == std::string::npos) return Stop("unclosed variable reference");
        const std::string name = s.substr(i + 1, e - i - 1);
        i = e + 1;
        QcReader::Variable var;
        std::string err;
        const VarLookup found = FindVar(c, name, var, err);
        if (found == VarLookup::BadIndex) return Stop(err);
        if (found == VarLookup::Unknown)
            return Stop("unknown variable \"$" + name + "$\"");
        if (var.list || !CondNumeric(var.text))
            return Stop("variable \"$" + name + "$\" is \"" + var.text +
                        "\", not an int or float");
        return std::strtod(var.text.c_str(), nullptr);
    }

    double Factor() {
        const char ch = Peek();
        if (ch == '-' || ch == '+') {
            i++;
            const double v = Factor();
            return ch == '-' ? -v : v;
        }
        if (ch == '(') {
            i++;
            const double v = Expr();
            if (Peek() != ')') return Stop("expected \")\"");
            i++;
            return v;
        }
        if (ch == '$') return Variable();
        if (std::isdigit(static_cast<unsigned char>(ch)) || ch == '.') return Number();
        return Stop(ch ? std::string("unexpected \"") + ch + "\"" : "the expression ends early");
    }

    double Term() {
        double v = Factor();
        for (char op = Peek(); ok && (op == '*' || op == '/'); op = Peek()) {
            i++;
            const double rhs = Factor();
            if (op == '/' && rhs == 0.0) return Stop("division by zero");
            v = op == '*' ? v * rhs : v / rhs;
        }
        return v;
    }

    double Expr() {
        double v = Term();
        for (char op = Peek(); ok && (op == '+' || op == '-'); op = Peek()) {
            i++;
            const double rhs = Term();
            v = op == '+' ? v + rhs : v - rhs;
        }
        return v;
    }
};

// Whole results print without a decimal point, so (2 * 3) can feed an int field.
static bool EvalArithmetic(QcReader& c, const Token& cmd, const std::string& expr, std::string& out) {
    ArithEval e{c, cmd, expr};
    const double v = e.Factor(); // the outer "( ... )" is itself one factor
    if (e.ok && e.Peek() != '\0') e.Stop("unexpected text after the closing \")\"");
    if (!e.ok) return false;

    char buf[64];
    if (v == std::floor(v) && std::fabs(v) < 1e15)
        std::snprintf(buf, sizeof(buf), "%lld", static_cast<long long>(v));
    else
        std::snprintf(buf, sizeof(buf), "%.10g", v);
    out = buf;
    return true;
}

static bool ReadVariableValue(QcReader& c, const Token& cmd, QcReader::Variable& value) {
    if (c.Eof()) return c.Fail(cmd.line, cmd.text + " expects a value");

    Token token = c.toks[c.pos++];
    if (!token.quoted && token.text == "[") {
        value.list = true;
        while (c.pos < c.toks.size()) {
            token = c.toks[c.pos++];
            if (!token.quoted) {
                if (token.text == "]") return true;
                if (token.text == "[")
                    return c.Fail(token.line, "nested variable lists are not supported");
                if (token.text == "{" || token.text == "}" ||
                    (!token.text.empty() && token.text[0] == '$' &&
                     VarRefEnd(token.text, 0) == std::string::npos))
                    return c.Fail(cmd.line, cmd.text + " list expects a closing \"]\"");
            }

            std::vector<Token> elements;
            if (token.expression) {
                std::string result;
                if (!EvalArithmetic(c, cmd, token.text, result)) return false;
                token.text = std::move(result);
                token.expression = false;
                elements.push_back(std::move(token));
            } else if (!ExpandVarTokens(c, token, elements)) {
                return false;
            }

            for (Token& element : elements) {
                if (!value.tokens.empty()) value.text += ' ';
                value.text += element.text;
                value.tokens.push_back(std::move(element));
            }
        }
        return c.Fail(cmd.line, cmd.text + " list expects a closing \"]\"");
    }
    if (token.expression)
        return EvalArithmetic(c, cmd, token.text, value.text);

    if (!token.quoted && !token.text.empty() && token.text[0] == '$') {
        if (VarRefEnd(token.text, 0) == std::string::npos)
            return c.Fail(cmd.line, cmd.text + " expects a value");

        const auto it = c.variables.find(token.text.substr(1, token.text.size() - 2));
        if (VarRefEnd(token.text, 0) == token.text.size() - 1 &&
            it != c.variables.end() && it->second.list) {
            value = it->second;
            return true;
        }
    }
    if (!ExpandVars(c, token)) return false;

    value.text = std::move(token.text);
    return true;
}

static bool SetVariable(QcReader& c, const Token& cmd, bool redefine) {
    if (!c.Eof() && !ExpandVars(c, c.toks[c.pos])) return false;

    std::string name;
    QcReader::Variable value;
    if (!c.Want("a name", cmd, name))
        return false;
    if (name.find_first_of("[]") != std::string::npos)
        return c.Fail(cmd.line, cmd.text + " \"" + name + "\": a name cannot "
                                "contain \"[\" or \"]\" - those index a list");
    if (!ReadVariableValue(c, cmd, value))
        return false;
    if (PinnedByDefVar(c, cmd, name))
        return true;

    const bool exists = c.variables.count(name) != 0;
    if (exists && !redefine)
        return c.Fail(cmd.line, "duplicate $definevariable \"" + name +
                                "\" - use $redefinevariable to change it");
    if (!exists && redefine)
        return c.Fail(cmd.line, "$redefinevariable \"" + name + "\" is not "
                                "defined - use $definevariable first");

    c.variables[name] = std::move(value);
    return true;
}

// $definevariable <name> <value>, <name> [<value> ...] or <name> (<arithmetic>);
// a list element may also be an (<arithmetic>).
bool CmdDefineVariable(QcReader& c, const Token& cmd) {
    return SetVariable(c, cmd, false);
}

// $redefinevariable accepts the same values and requires an existing name.
bool CmdRedefineVariable(QcReader& c, const Token& cmd) {
    return SetVariable(c, cmd, true);
}

// $definemacro <name> [<param>[=<default>] ...] <body> $endmacro.
// Parameters end at the first $command. Body references resolve on invocation.
bool CmdDefineMacro(QcReader& c, const Token& cmd) {
    std::string name;
    if (!c.Want("a name", cmd, name))
        return false;
    if (static_cast<int>(c.macros.size()) >= lim::kMaxMacros)
        return c.Fail(cmd.line, "too many macros (max " +
                                std::to_string(lim::kMaxMacros) + ")");
    std::string key = name;
    for (char& ch : key)
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    if (c.macros.count(key))
        return c.Fail(cmd.line, "duplicate $definemacro \"" + name + "\"");
    if (IsCommandName("$" + name))
        return c.Fail(cmd.line, "$definemacro \"" + name + "\" shadows the "
                                "built-in $" + name + " - pick another name");

    QcReader::Macro m;
    while (!c.AtCommand()) {
        const std::string declaration = c.toks[c.pos++].text;
        const size_t equal = declaration.find('=');
        const std::string p = declaration.substr(0, equal);
        if (p.empty())
            return c.Fail(cmd.line, "$definemacro \"" + name + "\": empty parameter name");
        for (const std::string& prev : m.params)
            if (_stricmp(prev.c_str(), p.c_str()) == 0)
                return c.Fail(cmd.line, "$definemacro \"" + name +
                                        "\": duplicate parameter \"" + p + "\"");
        m.params.push_back(p);
        if (equal != std::string::npos) {
            std::string value = declaration.substr(equal + 1);
            if (value.empty() && !c.Eof() && c.Cur().quoted)
                value = c.toks[c.pos++].text;
            m.defaults.emplace(p, std::move(value));
        }
        if (static_cast<int>(m.params.size()) > lim::kMaxMacroParams)
            return c.Fail(cmd.line, "$definemacro \"" + name + "\": too many "
                                    "parameters (max " +
                                    std::to_string(lim::kMaxMacroParams) + ")");
    }
    // body up to the matching $endmacro - a nested $definemacro takes its own
    const bool savedRaw = c.rawCollect;
    c.rawCollect = true;
    for (int depth = 1;;) {
        if (c.Eof()) {
            c.rawCollect = savedRaw;
            return c.Fail(cmd.line, "$definemacro \"" + name +
                                    "\" is missing its $endmacro");
        }
        const Token t = c.toks[c.pos++];
        if (!t.quoted && _stricmp(t.text.c_str(), "$definemacro") == 0) {
            depth++;
        } else if (!t.quoted && _stricmp(t.text.c_str(), "$endmacro") == 0) {
            if (--depth == 0)
                break;
        }
        m.body.push_back(t);
    }
    c.rawCollect = savedRaw;
    c.macros[key] = std::move(m);
    return true;
}

// $endmacro only ever closes a $definemacro body; on its own it is a typo.
bool CmdEndMacroOutside(QcReader& c, const Token& cmd) {
    return c.Fail(cmd.line, "$endmacro without a $definemacro");
}

// $<macroname> <arg> ... - splice the body in where the invocation stands, with
// $param$ replaced by the arguments. The spliced tokens are then parsed exactly
// as if written inline, so a macro can hold any commands at all.
bool ExpandMacro(QcReader& c, const Token& cmd, const QcReader::Macro& m) {
    if (++c.macroExpansions > lim::kMaxMacroExpansions)
        return c.Fail(cmd.line, "macro expansion limit reached (" +
                                std::to_string(lim::kMaxMacroExpansions) +
                                ") at \"" + cmd.text + "\" - a macro is recursive");
    std::vector<std::string> args;
    for (const std::string& p : m.params) {
        const auto fallback = m.defaults.find(p);
        if (c.AtCommand() && fallback != m.defaults.end()) {
            args.push_back(fallback->second);
            continue;
        }
        const std::string what = "an argument for \"" + p + "\"";
        std::string a;
        if (!c.Want(what.c_str(), cmd, a))
            return false;
        args.push_back(std::move(a));
    }
    std::vector<Token> body = m.body;
    for (Token& t : body) {
        t.apiSource = -1;
        SubstMacroParams(t, m.params, args);
    }
    c.SpliceAt(c.pos, body);
    return true;
}

// ---------------------------------------------------------------------------
// Conditionals - $if / $elif / $else and $switch / $case / $default
// ---------------------------------------------------------------------------
//
// Preprocessing, like the two above: the branch that wins is spliced into the
// token stream where the $if stood and runs as if it had been typed there; the
// branches that lose are dropped unread, so an unknown variable inside one is
// not an error. Comparison only - no parentheses, no None()/Not(), no in().

// "0", "false" and the empty string are false; anything else is true.
static bool CondTruthy(const std::string& s) {
    return !(s.empty() || s == "0" || _stricmp(s.c_str(), "false") == 0);
}

// Whole-token decimal number, so a comparison of two of them is numeric.
static bool CondNumeric(const std::string& s) {
    size_t i = (!s.empty() && (s[0] == '-' || s[0] == '+')) ? 1 : 0;
    bool digits = false;
    for (; i < s.size() && std::isdigit(static_cast<unsigned char>(s[i])); i++)
        digits = true;
    if (i < s.size() && s[i] == '.')
        for (i++; i < s.size() && std::isdigit(static_cast<unsigned char>(s[i])); i++)
            digits = true;
    return digits && i == s.size();
}

// Reversed spellings ("=!", "=>", "=<") are accepted as the same operator.
static bool IsCondOp(const std::string& s) {
    return s == "==" || s == "!=" || s == "=!" || s == ">" || s == "<" ||
           s == ">=" || s == "=>" || s == "<=" || s == "=<";
}

// Numeric when both sides are numbers, otherwise a case-SENSITIVE string
// compare - the same rule variable names follow.
static bool CondCompare(const std::string& lhs, const std::string& op, const std::string& rhs) {
    if (CondNumeric(lhs) && CondNumeric(rhs)) {
        const double l = std::strtod(lhs.c_str(), nullptr);
        const double r = std::strtod(rhs.c_str(), nullptr);
        if (op == "==") return l == r;
        if (op == "!=" || op == "=!") return l != r;
        if (op == ">") return l > r;
        if (op == "<") return l < r;
        if (op == ">=" || op == "=>") return l >= r;
        return l <= r;
    }
    const int c = lhs.compare(rhs);
    if (op == "==") return c == 0;
    if (op == "!=" || op == "=!") return c != 0;
    if (op == ">") return c > 0;
    if (op == "<") return c < 0;
    if (op == ">=" || op == "=>") return c >= 0;
    return c <= 0;
}

// One condition token. `literal` means the text IS the value (it was quoted or
// came out of a $name$ expansion); a bare word is a variable reference.
struct CondTok {
    std::string text;
    int line = 0;
    bool literal = false;
};

// Consume the '{' that opens a block body.
static bool ExpectBrace(QcReader& c, const Token& cmd) {
    if (c.Eof() || c.Cur().quoted || c.Cur().text != "{")
        return c.Fail(cmd.line, cmd.text + " expects a \"{\" block");
    c.pos++;
    return true;
}

// The tokens between a '{' (already consumed) and its matching '}' (dropped),
// kept raw so they expand where they are spliced rather than here.
static bool CollectBlock(QcReader& c, const Token& cmd, std::vector<Token>& body) {
    const bool savedRaw = c.rawCollect;
    c.rawCollect = true;
    for (int depth = 1;;) {
        if (c.Eof()) {
            c.rawCollect = savedRaw;
            return c.Fail(cmd.line, cmd.text + " is missing its closing \"}\"");
        }
        const Token t = c.toks[c.pos++];
        if (!t.quoted && t.text == "{") {
            depth++;
        } else if (!t.quoted && t.text == "}" && --depth == 0) {
            break;
        }
        body.push_back(t);
    }
    c.rawCollect = savedRaw;
    return true;
}

// Read a condition up to the '{' that opens its block, expanding $name$ as it
// goes. Operators are whitespace-separated tokens: "a == b", not "a==b".
static bool ReadCondition(QcReader& c, const Token& cmd, std::vector<CondTok>& out) {
    for (;;) {
        if (c.Eof() || (!c.Cur().quoted && c.Cur().text == "}"))
            return c.Fail(cmd.line, cmd.text + " is missing the \"{\" that opens its block");
        Token t = c.toks[c.pos++];
        if (!t.quoted && t.text == "{")
            break;
        std::vector<Token> values;
        if (!ExpandVarTokens(c, t, values)) return false;

        for (const Token& value : values)
            out.push_back({value.text, value.line, value.quoted || value.expanded});
    }
    if (out.empty())
        return c.Fail(cmd.line, cmd.text + " has an empty condition");
    return true;
}

// Flat recursive descent over the condition: or -> and -> comparison -> operand.
// Both sides of && and || are always evaluated, so an undefined variable in the
// half that cannot change the answer still reports itself.
struct CondEval {
    QcReader& c;
    const Token& cmd;
    const std::vector<CondTok>& toks;
    size_t pos = 0;
    bool ok = true;

    bool AtEnd() const { return pos >= toks.size(); }
    const std::string& Cur() const { return toks[pos].text; }

    bool Stop(int line, const std::string& msg) {
        c.Fail(line, cmd.text + ": " + msg);
        ok = false;
        return false;
    }

    // An operand: its value text (for a comparison) plus its own truth value.
    bool Operand(std::string& value) {
        value.clear();
        if (AtEnd())
            return Stop(cmd.line, "the condition ends early");
        const CondTok& t = toks[pos++];
        if (t.literal || CondNumeric(t.text)) {
            value = t.text;
            return CondTruthy(value);
        }
        QcReader::Variable var;
        std::string err;
        const VarLookup found = FindVar(c, t.text, var, err);
        if (found == VarLookup::BadIndex)
            return Stop(t.line, err);
        if (found == VarLookup::Unknown) {
            if (t.text.find_first_of("=<>&|") != std::string::npos)
                return Stop(t.line, "cannot read \"" + t.text + "\" - an operator "
                                    "needs a space on each side");
            return Stop(t.line, "unknown variable \"" + t.text + "\" - no "
                                "$definevariable for it above this line (a string "
                                "literal goes in quotes)");
        }
        value = var.text;
        return CondTruthy(value);
    }

    bool Comparison() {
        std::string lhs;
        const bool truth = Operand(lhs);
        if (!ok || AtEnd() || !IsCondOp(Cur()))
            return truth;
        const std::string op = toks[pos++].text;
        std::string rhs;
        Operand(rhs);
        return ok ? CondCompare(lhs, op, rhs) : false;
    }

    bool And() {
        bool r = Comparison();
        while (ok && !AtEnd() && Cur() == "&&") {
            pos++;
            const bool rhs = Comparison();
            r = r && rhs;
        }
        return r;
    }

    bool Or() {
        bool r = And();
        while (ok && !AtEnd() && Cur() == "||") {
            pos++;
            const bool rhs = And();
            r = r || rhs;
        }
        return r;
    }
};

static bool EvalCondition(QcReader& c, const Token& cmd, const std::vector<CondTok>& toks,
                   bool& result) {
    CondEval e{c, cmd, toks};
    const bool r = e.Or();
    if (!e.ok)
        return false;
    if (e.pos < toks.size())
        return c.Fail(toks[e.pos].line, cmd.text + ": unexpected \"" +
                                        toks[e.pos].text + "\" in the condition");
    result = r;
    return true;
}

// $ifdef <variable> - true when the name has a value, whatever that value is;
// $ifndef is the same read, negated.
// The name is taken bare and unexpanded; anything past it means a comparison
// was written, which belongs under $if.
static bool ReadDefName(QcReader& c, const Token& cmd, bool& result) {
    if (c.Eof() || c.Cur().quoted || c.Cur().text == "{" || c.Cur().text == "}")
        return c.Fail(cmd.line, cmd.text + " expects a variable name");
    const Token name = c.toks[c.pos++];
    if (c.Eof() || c.Cur().quoted || c.Cur().text != "{")
        return c.Fail(name.line, cmd.text + " takes one bare variable name - a "
                                 "condition belongs under $if, not " + cmd.text);
    c.pos++;
    result = c.variables.find(name.text) != c.variables.end();
    return true;
}

static void ReportBranch(const QcReader& c, const Token& first, const Token& last, bool active) {
    if (!pulse::api::Active() || first.apiSource < 0 || first.apiSource != last.apiSource ||
        first.line <= 0 || last.line < first.line)
        return;

    assert(static_cast<size_t>(first.apiSource) < c.apiSources.size());
    const auto& path = c.apiSources[static_cast<size_t>(first.apiSource)];
    pulse::api::Record("branch", "{\"file\":" + pulse::api::String(path) +
        ",\"firstLine\":" + std::to_string(first.line) + ",\"lastLine\":" +
        std::to_string(last.line) + ",\"active\":" + (active ? "true" : "false") + "}");
}

// $if <cond> { ... } [$elif <cond> { ... }]... [$else { ... }], and $ifdef /
// $ifndef with the same shape but a name check in every clause. Every clause's
// condition is evaluated even once one has won, so a typo in a later $elif is
// still reported; only the BODIES of the losers go unread.
static bool IfChain(QcReader& c, const Token& cmd, bool ifdef, bool negate = false) {
    std::vector<Token> chosen;
    bool taken = false;
    for (Token clause = cmd;;) {
        bool val = false;
        std::vector<Token> body;
        if (ifdef) {
            if (!ReadDefName(c, clause, val))
                return false;
            val = val != negate;
        } else {
            std::vector<CondTok> cond;
            if (!ReadCondition(c, clause, cond) || !EvalCondition(c, clause, cond, val))
                return false;
        }
        if (!CollectBlock(c, clause, body))
            return false;
        ReportBranch(c, clause, c.toks[c.pos - 1], val && !taken);
        if (val && !taken) {
            taken = true;
            chosen = std::move(body);
        }
        if (c.Eof() || c.Cur().quoted || _stricmp(c.Cur().text.c_str(), "$elif") != 0)
            break;
        clause = c.toks[c.pos++];
    }
    if (!c.Eof() && !c.Cur().quoted && _stricmp(c.Cur().text.c_str(), "$else") == 0) {
        const Token els = c.toks[c.pos++];
        std::vector<Token> body;
        if (!ExpectBrace(c, els) || !CollectBlock(c, els, body))
            return false;
        ReportBranch(c, els, c.toks[c.pos - 1], !taken);
        if (!taken)
            chosen = std::move(body);
    }
    c.SpliceAt(c.pos, chosen);
    return true;
}

bool CmdIf(QcReader& c, const Token& cmd) { return IfChain(c, cmd, false); }
bool CmdIfdef(QcReader& c, const Token& cmd) { return IfChain(c, cmd, true); }
bool CmdIfndef(QcReader& c, const Token& cmd) { return IfChain(c, cmd, true, /*negate=*/true); }

// $switch <variable> { $case <value> { ... } ... $default { ... } }. The value
// compare is exact - a $case is a label, not a condition.
bool CmdSwitch(QcReader& c, const Token& cmd) {
    if (c.Eof() || (!c.Cur().quoted && c.Cur().text == "{"))
        return c.Fail(cmd.line, "$switch expects a variable name");
    const Token var = c.toks[c.pos++];
    if (HasVarRef(var.text))
        return c.Fail(var.line, "$switch takes the bare variable name, not \"" +
                                var.text + "\"");
    QcReader::Variable found;
    std::string err;
    const VarLookup lookup = FindVar(c, var.text, found, err);
    if (lookup == VarLookup::BadIndex)
        return c.Fail(var.line, "$switch: " + err);
    if (lookup == VarLookup::Unknown)
        return c.Fail(var.line, "$switch: unknown variable \"" + var.text +
                                "\" - no $definevariable for it above this line");
    const std::string value = found.text;
    if (!ExpectBrace(c, cmd))
        return false;

    std::vector<Token> chosen, fallback;
    bool taken = false, hasDefault = false;
    Token defaultFirst, defaultLast;
    for (;;) {
        if (c.Eof())
            return c.Fail(cmd.line, "$switch is missing its closing \"}\"");
        const Token t = c.toks[c.pos++];
        if (!t.quoted && t.text == "}")
            break;
        if (t.quoted || _stricmp(t.text.c_str(), "$case") != 0) {
            if (t.quoted || _stricmp(t.text.c_str(), "$default") != 0)
                return c.Fail(t.line, "$switch: expected $case or $default, got \"" +
                                      t.text + "\"");
            if (hasDefault)
                return c.Fail(t.line, "$switch has more than one $default");
            hasDefault = true;
            defaultFirst = t;
            if (!ExpectBrace(c, t) || !CollectBlock(c, t, fallback))
                return false;
            defaultLast = c.toks[c.pos - 1];
            continue;
        }
        if (c.Eof() || (!c.Cur().quoted && (c.Cur().text == "{" || c.Cur().text == "}")))
            return c.Fail(t.line, "$case expects a value");
        Token label = c.toks[c.pos++];
        if (!ExpandVars(c, label))
            return false;
        std::vector<Token> body;
        if (!ExpectBrace(c, t) || !CollectBlock(c, t, body))
            return false;
        ReportBranch(c, t, c.toks[c.pos - 1], !taken && label.text == value);
        if (!taken && label.text == value) {
            taken = true;
            chosen = std::move(body);
        }
    }
    if (!hasDefault)
        return c.Fail(cmd.line, "$switch requires a $default - say what happens "
                                "when no $case matches, even if it is nothing");
    ReportBranch(c, defaultFirst, defaultLast, !taken);
    if (!taken)
        chosen = std::move(fallback);
    c.SpliceAt(c.pos, chosen);
    return true;
}

// CmdIf and CmdSwitch consume their own clauses, so one reaching command
// position is standing on its own.
bool CmdElifOutside(QcReader& c, const Token& cmd) {
    return c.Fail(cmd.line, cmd.text + " without an $if above it");
}

bool CmdCaseOutside(QcReader& c, const Token& cmd) {
    return c.Fail(cmd.line, cmd.text + " outside a $switch body");
}

} // namespace pulse::loader::detail
