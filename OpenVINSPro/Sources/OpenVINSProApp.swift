import SwiftUI
import UIKit

@main
struct OpenVINSProApp: App {
    @StateObject private var controller = VIOSessionController()

    var body: some Scene {
        WindowGroup {
            ContentView()
                .environmentObject(controller)
                .preferredColorScheme(.dark)
                .onChange(of: controller.mode) { _, newMode in
                    UIApplication.shared.isIdleTimerDisabled = (newMode != .idle)
                }
        }
    }
}
