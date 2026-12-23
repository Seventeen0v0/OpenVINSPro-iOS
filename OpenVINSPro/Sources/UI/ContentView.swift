import SwiftUI

struct ContentView: View {
    @EnvironmentObject var controller: VIOSessionController
    @State private var selectedTab: Int = 0

    var body: some View {
        ZStack(alignment: .top) {
            TabView(selection: $selectedTab) {
                LiveVIOView()
                    .tabItem {
                        Label("实时 VIO", systemImage: "viewfinder.circle.fill")
                    }
                    .tag(0)

                CalibrationWizardView()
                    .tabItem {
                        Label("标定向导", systemImage: "slider.horizontal.3")
                    }
                    .tag(1)

                ReplayView()
                    .tabItem {
                        Label("回放导出", systemImage: "clock.arrow.circlepath")
                    }
                    .tag(2)
            }
            .tint(Color(red: 0.22, green: 0.74, blue: 0.97))

            if let err = controller.lastError {
                HStack(spacing: 10) {
                    Image(systemName: "exclamationmark.triangle.fill")
                        .foregroundColor(.yellow)
                    Text(err)
                        .font(.footnote)
                        .foregroundColor(.white)
                        .lineLimit(3)
                    Spacer()
                    Button {
                        controller.lastError = nil
                    } label: {
                        Image(systemName: "xmark.circle.fill")
                            .foregroundColor(.white.opacity(0.8))
                    }
                }
                .padding(.horizontal, 14)
                .padding(.vertical, 10)
                .background(Color.red.opacity(0.88))
                .cornerRadius(12)
                .padding(.horizontal, 12)
                .padding(.top, 8)
                .transition(.move(edge: .top).combined(with: .opacity))
            }
        }
        .animation(.easeInOut(duration: 0.2), value: controller.lastError)
    }
}
