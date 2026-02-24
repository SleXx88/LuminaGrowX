#pragma once

// =============================================================================
// LuminaGrowX - Private Secrets
// =============================================================================
// ACHTUNG: Diese Datei wird NICHT in Git eingecheckt (.gitignore).
// Hier kommen sensible Daten rein wie API-Tokens.

namespace lumina {
    namespace secrets {
        // Dein GitHub Fine-grained Personal Access Token
        // Erfordert mindestens: Read-access to contents and metadata
        constexpr const char* GITHUB_TOKEN = "*****";
    }
}
