// Reconstruit un objet à partir de photos prises tout autour (Object Capture d'Apple, sur ce Mac, sans Internet).
// swiftc -O photos_vers_modele.swift -o /tmp/photos_vers_modele && /tmp/photos_vers_modele DOSSIER_PHOTOS DOSSIER_SORTIE [preview|reduced|medium|full]
import Foundation
import RealityKit

@main struct Main {
    static func main() async throws {
        let a = CommandLine.arguments
        guard a.count > 2 else { print("usage : photos_vers_modele PHOTOS SORTIE [preview|reduced|medium|full]"); exit(2) }
        guard PhotogrammetrySession.isSupported else { print("Ce Mac ne sait pas reconstruire un objet depuis des photos."); exit(1) }
        let out = URL(fileURLWithPath: a[2], isDirectory: true)
        try FileManager.default.createDirectory(at: out, withIntermediateDirectories: true)
        var config = PhotogrammetrySession.Configuration()
        config.featureSensitivity = .high
        let session = try PhotogrammetrySession(input: URL(fileURLWithPath: a[1], isDirectory: true), configuration: config)
        let details: [String: PhotogrammetrySession.Request.Detail] = ["preview": .preview, "reduced": .reduced, "medium": .medium, "full": .full]
        try session.process(requests: [.modelFile(url: out, detail: details[a.count > 3 ? a[3] : "medium"] ?? .medium)])
        for try await o in session.outputs {
            switch o {
            case .requestError(_, let e): print("Échec : \(e)"); exit(1)
            case .invalidSample(let i, let why): print("Photo \(i) écartée : \(why)")
            case .processingComplete: print("Modèle écrit dans \(out.path)"); exit(0)
            default: break
            }
        }
    }
}
