"""Open the Lingkar Teknik frontend in a Jetson desktop window."""

from pathlib import Path
import subprocess

import gi

gi.require_version("Gtk", "3.0")
gi.require_version("WebKit2", "4.0")

from gi.repository import GLib, Gtk, WebKit2


class Dashboard(Gtk.Application):
    def __init__(self):
        super().__init__(application_id="id.ac.ugm.LingkarTeknikMaps")
        self.window = None

    def do_activate(self):
        if self.window is not None:
            self.window.present()
            return

        manager = WebKit2.WebsiteDataManager(
            base_data_directory=str(Path(GLib.get_user_data_dir()) / "lingkar-teknik-maps"),
            base_cache_directory=str(Path(GLib.get_user_cache_dir()) / "lingkar-teknik-maps"),
        )
        context = WebKit2.WebContext.new_with_website_data_manager(manager)
        view = WebKit2.WebView.new_with_context(context)
        view.connect("create", self.open_link)
        self.window = Gtk.ApplicationWindow(application=self, title="Navigasi Lingkar Teknik")
        self.window.set_default_size(1220, 800)
        self.window.set_icon_name("applications-internet")
        header = Gtk.HeaderBar(title="Navigasi Lingkar Teknik", show_close_button=True)
        prepare = Gtk.Button(label="Siapkan navigasi")
        prepare.connect("clicked", self.prepare_navigation)
        header.pack_end(prepare)
        self.window.set_titlebar(header)
        self.window.connect("destroy", self.clear_window)
        self.window.add(view)
        self.window.show_all()
        frontend = Path(__file__).resolve().parent.parent / "navigasi" / "index.html"
        view.load_uri(f"http://127.0.0.1:8765/?mode=map-only&desktop={frontend.stat().st_mtime_ns}")

    def prepare_navigation(self, _button):
        workspace = Path(__file__).resolve().parents[2]
        try:
            subprocess.Popen([
                "gnome-terminal", "--working-directory", str(workspace), "--",
                "bash", "-c", 'flock --nonblock "$XDG_RUNTIME_DIR/ev-navigation-desktop.lock" '
                'bash ./jalankan_uji_lokalisasi.sh --gerak; '
                'status=$?; if ((status)); then read -rp "Tekan Enter untuk menutup. "; fi',
            ])
        except OSError:
            dialog = Gtk.MessageDialog(
                transient_for=self.window, modal=True, buttons=Gtk.ButtonsType.OK,
                message_type=Gtk.MessageType.ERROR, text="Terminal navigasi gagal dibuka.")
            dialog.run()
            dialog.destroy()

    def clear_window(self, _window):
        self.window = None

    def open_link(self, parent, _action):
        view = WebKit2.WebView.new_with_related_view(parent)
        window = Gtk.ApplicationWindow(application=self, title="Informasi akses gedung")
        window.set_default_size(1040, 720)
        window.add(view)
        view.connect("ready-to-show", lambda _view: window.show_all())
        view.connect("close", lambda _view: window.destroy())
        return view


if __name__ == "__main__":
    raise SystemExit(Dashboard().run())
