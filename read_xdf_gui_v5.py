"""
Tkinter-based GUI to browse and visualize .xdf files under the Data/ folder.

Usage:
  - Create and activate a Python virtual environment
  - pip install -r requirements.txt
  - python read_xdf_gui.py

The GUI lists found .xdf files, allows selecting one, then loads it with pyxdf
and plots the first EEG stream channels using Matplotlib embedded in Tkinter.
"""
import os
import threading
import traceback
import sys
import re
import tkinter as tk
from tkinter import ttk, messagebox, filedialog

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import mne
from scipy.signal import welch

try:
    from PIL import Image, ImageDraw
except Exception:
    Image = None
    ImageDraw = None

try:
    import pyxdf
except Exception:
    pyxdf = None


ROOT = os.path.join(os.path.dirname(__file__), "Data")

######
eeg_ch = ['obci_eeg1', 'obci_eeg2', 'obci_acc1']
pupil_ch = ['pupil_capture', 'pupil_capture_fixations', 'pupil_capture_pupillometry_only']
emotibit_ch = ['MAG_X', 'PPG_GRN', 'TEMP1', 'SCR_RIS', 'EDA', 'SCR_FREQ', 'PPG_IR', 'GYRO_X', 
          'MAG_Y', 'ACC_X', 'MAG_Z', 'GYRO_Z', 'ACC_Z', 'PPG_RED', 'GYRO_Y', 'SCR_AMP', 'HR', 'ACC_Y']
all_ch = eeg_ch + pupil_ch + emotibit_ch
selected_emotibit_ch = ['PPG_GRN', 'PPG_IR', 'HR','TEMP1', 'EDA',  'ACC_X', 'ACC_Y', 'ACC_Z']

channel_mapping = {
    1: "Fp1",      # Frontal-Polar (Left)
    2: "Fp2",      # Frontal-Polar (Right)
    3: "F7",       # Frontal Lateral (Left)
    4: "F3",       # Frontal (Left)
    5: "Fz",       # Frontal Midline
    6: "F4",       # Frontal (Right)
    7: "F8",       # Frontal Lateral (Right)
    8: "T7",    # Temporal (Left) – sometimes labeled T3 or T7
    9: "C3",       # Central (Left)
    10: "Cz",      # Central Midline
    11: "C4",      # Central (Right)
    12: "T8",   # Temporal (Right) – sometimes labeled T4 or T8
    13: "P3",      # Parietal (Left)
    14: "P4",      # Parietal (Right)
    15: "O1",      # Occipital (Left)
    16: "O2"       # Occipital (Right)
}
def normalize(sig):
    return (sig - np.min(sig)) / (np.max(sig) - np.min(sig))

############
def read_xdf(filepath):
    streams, header = pyxdf.load_xdf(filepath)
    return streams, header

def get_one_data(streams, name):
    for j in range(len(streams)):
        if streams[j]['info']['name'][0] == name:
            i = j
            break
    assert name == streams[i]['info']['name'][0], f"Cannot find stream {name}"
    calm_arr = streams[i]['time_series']
    eeg_data = pd.DataFrame(calm_arr)
    if name.startswith('pupil'):
        eeg_data.columns = get_pupil_ch_names(streams[i])
    eeg_data['time_stamp'] = streams[i]['time_stamps']

    return eeg_data
def get_pupil_ch_names(stream):
    desc = stream['info']['desc']
    channel_list = desc[0]['channels'][0]['channel']
    channel_names = [ch['label'][0] for ch in channel_list]
    return channel_names

def get_data(streams, keys = []):
    
    data_dict = {}
    for i in range(0,len(streams)):
        try:
            # name = streams[i]['info']['name'][0]
            # data_arr = streams[i]['time_series']
            # data = pd.DataFrame(data_arr)
            # data['time_stamp'] = streams[i]['time_stamps']
            # data_dict[name] = data
            
            name = streams[i]['info']['name'][0]
            data_dict[name] = get_one_data(streams, name)
        except:
            print(i, streams[i]['info']['name'][0])
            continue

    #data_dict.keys()
    return_dict = {}
    for name in keys:
        if name not in data_dict.keys():
            print(f"Cannot find {name} in the data stream")
            continue
        else:
            return_dict[name] = get_one_data(streams, name)
            total_time = return_dict[name]['time_stamp'].max() - return_dict[name]['time_stamp'].min()
            total_samples = len(return_dict[name])
            fs = total_samples / total_time
            print(f"Time for {name} is {total_time:.2f} seconds")
            print(f"Sampling rate for {name} is {fs:.2f} Hz")
            print(f"Number of samples for {name} is {total_samples}")
    
    return data_dict
######


def create_logo_image(size=64):
    """Create a simple XDF Viewer logo (brain waves theme).
    Returns a PhotoImage suitable for Tkinter.
    """
    if Image is None:
        return None
    
    try:
        # Create a simple logo: blue background with a stylized waveform/brain icon
        img = Image.new('RGB', (size, size), color=(240, 240, 245))
        draw = ImageDraw.Draw(img)
        
        # Draw background circle
        margin = 2
        draw.ellipse([margin, margin, size-margin, size-margin], 
                     fill=(30, 60, 130), outline=(10, 30, 100), width=2)
        
        # Draw a simple brain/wave pattern inside
        wave_points = []
        for i in range(size - 4):
            x = margin + 2 + i
            # Simple sine wave pattern scaled to fit
            y_center = size // 2
            amplitude = 6
            freq = 0.15
            y = y_center - amplitude * np.sin(freq * i)
            wave_points.append((x, y))
        
        if len(wave_points) > 1:
            draw.line(wave_points, fill=(100, 200, 255), width=2)
        
        # Convert PIL Image to PhotoImage
        return ImageDraw.ImageDraw._getexif  # placeholder; actual conversion below
        
    except Exception as e:
        print(f"Error creating logo: {e}")
        return None


######


def find_xdf_files(root):
    """Find all .xdf files under root directory."""
    files = []
    for dirpath, dirnames, filenames in os.walk(root):
        for fn in filenames:
            if fn.lower().endswith('.xdf'):
                files.append(os.path.join(dirpath, fn))
    return sorted(files)


def parse_bids_filename(filename):
    """Parse BIDS-style filename to extract participant, session, run, modality.
    
    Expected format: sub-P###_ses-S###_task-*_run-###_<modality>.xdf
    Returns dict with keys: participant, session, run, modality (or None if parsing fails).
    """
    # Pattern: sub-P001_ses-S001_task-Default_run-001_eeg.xdf
    # Matches: sub-([^_]+) = participant, ses-([^_]+) = session, run-(\d+) = run, _([^_.]+) = modality
    pattern = r'sub-([^_]+).*ses-([^_]+).*run-(\d+).*_([^_.]+)(?:_[^.]*)*\.xdf'
    match = re.search(pattern, filename, re.IGNORECASE)
    if match:
        return {
            'participant': match.group(1),
            'session': match.group(2),
            'run': match.group(3),
            'modality': match.group(4).lower()
        }
    return None


def filter_xdf_files(files, participant=None, session=None, run=None, modality=None):
    """Filter XDF files by BIDS criteria."""
    result = []
    for f in files:
        basename = os.path.basename(f)
        parsed = parse_bids_filename(basename)
        if not parsed:
            continue
        
        # Apply filters (compare run as integers to handle '001' vs '1')
        if participant and parsed['participant'] != participant:
            continue
        if session and parsed['session'] != session:
            continue
        if run:
            try:
                if int(parsed['run']) != int(run):
                    continue
            except ValueError:
                continue
        if modality and parsed['modality'] != modality:
            continue
        
        result.append(f)
    return result


def clear_canvas(widget):
    for child in widget.winfo_children():
        child.destroy()


def draw_figure(container, figure):
    clear_canvas(container)
    canvas = FigureCanvasTkAgg(figure, master=container)
    canvas.draw()
    widget = canvas.get_tk_widget()
    widget.pack(fill='both', expand=1)


def load_and_prepare(path, parent):
    """Background loader: loads the XDF and prepares data_dict, then
    schedules a UI update on the Tk main thread via parent.after.
    """
    try:
        parent.status_var.set('Loading...')
        if pyxdf is None:
            raise RuntimeError('pyxdf is not installed. Install from requirements.txt')

        streams, header = read_xdf(path)
        data_dict = get_data(streams)

        # schedule UI update in main thread
        parent.after(0, lambda: parent.on_file_loaded(data_dict, path))

    except Exception as e:
        traceback.print_exc()
        parent.after(0, lambda: parent.status_var.set('Error loading file'))
        parent.after(0, lambda: messagebox.showerror('Error', f'Error loading {path}:\n{e}'))


class XDFViewer(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title('Data Validation Tool - MINDxAI Lab')
        self.geometry('1600x500')

        self.status_var = tk.StringVar(value='Ready')
        self.root_dir = ROOT
        self.current_data_dict = {}
        self.all_xdf_files = []
        self.search_performed = False

        self.create_widgets()
        self.refresh_file_list()
        # Ensure we clean up on window close
        self.protocol('WM_DELETE_WINDOW', self.on_close)

    def create_widgets(self):
        # --- HEADER WITH LOGO ---
        header = ttk.Frame(self)
        header.pack(fill='x', padx=10, pady=(10, 5))
        
        # Logo placeholder (stylized brain/wave icon)
        # logo_label = ttk.Label(header, text='🧠', font=('Arial', 24))
        # logo_label.pack(side='left', padx=(0, 10))
        
        # Title and subtitle
        title_frame = ttk.Frame(header)
        title_frame.pack(side='left', fill='x', expand=True)
        ttk.Label(title_frame, text='Data Validation Tool', font=('Arial', 14, 'bold')).pack(anchor='w')
        ttk.Label(title_frame, text='MINDxAI Lab', font=('Arial', 9), foreground='gray').pack(anchor='w')
        
        # Main container using PanedWindow for adjustable divider
        main = ttk.PanedWindow(self, orient='horizontal')
        main.pack(fill='both', expand=True, padx=10, pady=10)

        # --- LEFT PANEL: BIDS FORM ---
        left = ttk.LabelFrame(main, text='BIDS File Browser', padding=10)
        main.add(left, weight=0)

        # Study Root
        ttk.Label(left, text='Study Root:', font=('Arial', 10, 'bold')).grid(row=0, column=0, sticky='w', pady=(0, 5))
        root_frame = ttk.Frame(left)
        root_frame.grid(row=0, column=1, sticky='ew', pady=(0, 5))
        self.root_var = tk.StringVar(value=self.root_dir)
        ttk.Entry(root_frame, textvariable=self.root_var, width=20).pack(side='left', fill='x', expand=True)
        ttk.Button(root_frame, text='Browse...', command=self.browse_root).pack(side='left', padx=(5, 0))

        # Participant
        ttk.Label(left, text='Participant (%p):', font=('Arial', 10)).grid(row=1, column=0, sticky='w', pady=5)
        self.participant_var = tk.StringVar()
        ttk.Entry(left, textvariable=self.participant_var, width=20).grid(row=1, column=1, sticky='ew', pady=5)

        # Session
        ttk.Label(left, text='Session (%s):', font=('Arial', 10)).grid(row=2, column=0, sticky='w', pady=5)
        self.session_var = tk.StringVar()
        ttk.Entry(left, textvariable=self.session_var, width=20).grid(row=2, column=1, sticky='ew', pady=5)

        # Run
        ttk.Label(left, text='Run (%r):', font=('Arial', 10)).grid(row=3, column=0, sticky='w', pady=5)
        self.run_var = tk.StringVar()
        ttk.Entry(left, textvariable=self.run_var, width=20).grid(row=3, column=1, sticky='ew', pady=5)

        # Modality
        ttk.Label(left, text='Modality (%m):', font=('Arial', 10)).grid(row=4, column=0, sticky='w', pady=5)
        self.modality_var = tk.StringVar()
        modality_combo = ttk.Combobox(left, textvariable=self.modality_var, 
                                       values=['eeg', 'multi', ''], state='normal', width=20)
        modality_combo.grid(row=4, column=1, sticky='ew', pady=5)

        # Pre-populate
        self.prefill()

        # Buttons
        btn_frame = ttk.Frame(left)
        btn_frame.grid(row=5, column=0, columnspan=2, sticky='ew', pady=(15, 0))
        ttk.Button(btn_frame, text='Search', command=self.apply_filters).pack(side='left', padx=(0, 5))
        ttk.Button(btn_frame, text='Clear', command=self.clear_filters).pack(side='left', padx=5)
        ttk.Button(btn_frame, text='Refresh', command=self.refresh_file_list).pack(side='left', padx=5)

        # Matching files listbox
        ttk.Label(left, text='Matching Files:', font=('Arial', 10, 'bold')).grid(row=6, column=0, columnspan=2, sticky='w', pady=(6, 5))
        self.file_listbox = tk.Listbox(left, width=20, height=6)
        self.file_listbox.grid(row=7, column=0, columnspan=2, sticky='nsew', pady=(0, 5))
        self.file_listbox.bind('<<ListboxSelect>>', self.on_file_select)

        sb = ttk.Scrollbar(left, orient='vertical', command=self.file_listbox.yview)
        sb.grid(row=7, column=2, sticky='ns', pady=(0, 5))
        self.file_listbox.config(yscrollcommand=sb.set)

        # Streams info box (shows stream names from loaded file)
        ttk.Label(left, text='Number of streams:', font=('Arial', 10, 'bold')).grid(row=8, column=0, columnspan=2, sticky='w', pady=(6, 5))
        self.stream_info = tk.Listbox(left, width=20, height=1, exportselection=False)
        self.stream_info.grid(row=9, column=0, columnspan=2, sticky='nsew', pady=(0, 5))
        stream_sb = ttk.Scrollbar(left, orient='vertical', command=self.stream_info.yview)
        stream_sb.grid(row=9, column=2, sticky='ns', pady=(0, 5))
        self.stream_info.config(yscrollcommand=stream_sb.set)

        # Stream filter buttons
        stream_btn_frame = ttk.Frame(left)
        stream_btn_frame.grid(row=10, column=0, columnspan=2, sticky='ew', pady=(6, 0))
        ttk.Button(stream_btn_frame, text='EEG', command=self.filter_stream_eeg).pack(side='left', padx=(0, 3))
        ttk.Button(stream_btn_frame, text='Emotibit', command=self.filter_stream_emotibit).pack(side='left', padx=3)
        ttk.Button(stream_btn_frame, text='Pupil', command=self.filter_stream_pupil).pack(side='left', padx=3)

        # Configure grid weight
        left.columnconfigure(1, weight=1)
        left.rowconfigure(7, weight=1)

        # --- RIGHT PANEL: STREAM SELECTOR & PLOT ---
        right = ttk.LabelFrame(main, text='Data Visualization', padding=10)
        main.add(right, weight=1)

        # Stream selector
        ttk.Label(right, text='Select stream to plot:', font=('Arial', 10)).pack(anchor='w', pady=(0, 5))
        self.stream_var = tk.StringVar()
        self.stream_combo = ttk.Combobox(right, textvariable=self.stream_var, state='disabled')
        self.stream_combo.pack(fill='x', pady=(0, 10))
        self.stream_combo.bind('<<ComboboxSelected>>', self.on_stream_selected)

        # Canvas for plot (start empty with placeholder)
        self.canvas_frame = ttk.Frame(right)
        self.canvas_frame.pack(fill='both', expand=True)
        # show placeholder message until a stream is plotted
        self._placeholder_label = ttk.Label(self.canvas_frame, text='No data loaded. Select a file to plot.', anchor='center')
        self._placeholder_label.pack(expand=True)

        # Status bar
        status_bar = ttk.Frame(self)
        status_bar.pack(fill='x', side='bottom')
        ttk.Label(status_bar, textvariable=self.status_var, relief='sunken').pack(side='left', fill='x', expand=True, padx=5, pady=5)

    def browse_root(self):
        """Open directory browser to select study root."""
        dirname = filedialog.askdirectory(title='Select Study Root Directory', initialdir=self.root_dir)
        if dirname:
            self.root_dir = dirname
            self.root_var.set(dirname)
            self.refresh_file_list()

    def clear_ui_panels(self):
        """Clear matching files list, stream info, and data visualization area.
        This is intended to be called immediately when Search/Clear/Refresh
        actions begin so the UI shows a clean state while work proceeds.
        """
        try:
            # clear matching files list
            if hasattr(self, 'file_listbox'):
                self.file_listbox.delete(0, tk.END)
        except Exception:
            pass
        try:
            # clear streams info
            if hasattr(self, 'stream_info'):
                self.stream_info.delete(0, tk.END)
        except Exception:
            pass
        try:
            # clear current data holdings
            self.current_data_dict = {}
        except Exception:
            pass
        try:
            # reset stream selector
            if hasattr(self, 'stream_combo'):
                self.stream_combo.configure(values=[], state='disabled')
            if hasattr(self, 'stream_var'):
                self.stream_var.set('')
        except Exception:
            pass
        try:
            # clear plot canvas and show placeholder
            clear_canvas(self.canvas_frame)
            self._placeholder_label = ttk.Label(self.canvas_frame, text='No data loaded. Select a file to plot.', anchor='center')
            self._placeholder_label.pack(expand=True)
        except Exception:
            pass
        try:
            # reset status to a neutral ready state
            self.status_var.set('Ready')
        except Exception:
            pass

    def prefill(self):
        """Prefill form fields with default BIDS values."""
        self.participant_var.set('P001')
        self.session_var.set('S000')
        self.run_var.set('1')
        self.modality_var.set('eeg')

    def refresh_file_list(self):
        """Rescan the Data folder for all .xdf files."""
        # Clear UI first so the panels are empty while rescanning
        try:
            self.clear_ui_panels()
        except Exception:
            pass
        self.all_xdf_files = find_xdf_files(self.root_dir) if os.path.isdir(self.root_dir) else []
        # Don't apply filters automatically - wait for Search button click
        self.status_var.set(f'Found {len(self.all_xdf_files)} total files. Click Search to filter.')

    def apply_filters(self):
        """Filter files based on current form inputs and update listbox."""
        # clear UI immediately when Search begins
        try:
            self.clear_ui_panels()
        except Exception:
            pass

        participant = self.participant_var.get().strip() or None
        session = self.session_var.get().strip() or None
        run = self.run_var.get().strip() or None
        modality = self.modality_var.get().strip() or None

        filtered = filter_xdf_files(self.all_xdf_files, participant, session, run, modality)

        # Update listbox
        self.file_listbox.delete(0, tk.END)
        for f in filtered:
            # Show relative path for readability
            rel_path = os.path.relpath(f, start=self.root_dir)
            self.file_listbox.insert(tk.END, rel_path)

        self.status_var.set(f'Found {len(filtered)} matching files')
        self.search_performed = True

    def clear_filters(self):
        """Clear all filter input fields."""
        # Clear UI immediately when user clicks Clear
        try:
            self.clear_ui_panels()
        except Exception:
            pass

        self.participant_var.set('')
        self.session_var.set('')
        self.run_var.set('')
        self.modality_var.set('')
        # Apply filters (will repopulate listbox as appropriate)
        self.apply_filters()

    def on_file_select(self, event):
        """Handle file selection from listbox."""
        if not self.file_listbox.curselection():
            return
        idx = self.file_listbox.curselection()[0]
        rel_path = self.file_listbox.get(idx)
        
        # Reconstruct full path
        full_path = os.path.join(self.root_dir, rel_path)
        
        # Load file in background thread
        t = threading.Thread(target=load_and_prepare, args=(full_path, self), daemon=True)
        t.start()

    def on_file_loaded(self, data_dict, path):
        """Called on the main thread when a file has been loaded in background.
        Populate the stream dropdown and make the first stream the default selection.
        """
        try:
            self.current_data_dict = data_dict
            keys = list(data_dict.keys())
            if not keys:
                self.status_var.set(f'Loaded {os.path.basename(path)} but no usable streams found')
                self.stream_combo.configure(state='disabled')
                return

            # populate combobox but do NOT auto-plot; wait for user to choose
            self.stream_combo.configure(values=keys, state='readonly')
            # don't pre-select a stream to avoid immediate plotting
            try:
                self.stream_var.set('')
            except Exception:
                pass

            # populate the streams info listbox below matching files
            try:
                self.stream_info.delete(0, tk.END)
                self.stream_info.insert(tk.END, f'Found {len(keys)} stream(s)')
                # check if all eeg channels are present
                eeg_absent = False
                for ch in eeg_ch:
                    if ch not in keys:
                        eeg_absent = True
                        break
                if eeg_absent:
                    messagebox.showwarning('EEG Channels Not Found', 'Not all expected EEG streams were found in the file. Please check the file.')
                # check emotibit channels
                emotibit_absent = False
                for ch in emotibit_ch:
                    if ch not in keys:
                        emotibit_absent = True
                        break
                if emotibit_absent:
                    messagebox.showwarning('Emotibit Channels Not Found', 'Not all expected Emotibit streams were found in the file. Please check the file.')
                # check pupil capture channels
                pupil_absent = False
                for ch in pupil_ch:
                    if ch not in keys:
                        pupil_absent = True
                        break
                if pupil_absent:
                    messagebox.showwarning('Pupil Channels Not Found', 'Not all expected Pupil streams were found in the file. Please check the file.')
                
                # if len(keys) != 24:
                #     messagebox.showwarning('All Channels Not Found', f'Expected 24 streams but found {len(keys)} streams. Please check the file.')
            except Exception:
                pass

            # concise status
            self.status_var.set(f'Loaded {os.path.basename(path)}.')
        except Exception:
            traceback.print_exc()
            messagebox.showerror('Error', 'Failed to process loaded streams')

    def on_stream_selected(self, event):
        self.plot_selected_stream()

    def filter_stream_eeg(self):
        """Filter streams to show only EEG."""
        self.stream_combo.set('EEG')
        #self.plot_selected_stream()
        self.plot_eeg_stacked()

    def filter_stream_emotibit(self):
        """Filter streams to show only Emotibit."""
        self.stream_combo.set('Emotibit')
        self.plot_emotibit()

    def filter_stream_pupil(self):
        """Filter streams to show only Pupil."""
        self.stream_combo.set('Pupil')
        self.plot_pupil()

    def on_close(self):
        """Clean shutdown: close figures and destroy main window."""
        try:
            self.status_var.set('Exiting...')
        except Exception:
            pass
        try:
            # Close Matplotlib figures to release resources
            plt.close('all')
        except Exception:
            pass
        try:
            # Destroy the Tk window and quit mainloop
            self.quit()
            self.destroy()
        except Exception:
            pass
        try:
            # Ensure process exits
            sys.exit(0)
        except SystemExit:
            # normal exit
            return

    def plot_selected_stream(self):
        """Plot the currently selected stream from self.current_data_dict."""
        name = self.stream_var.get()
        if not name:
            return
        
        # convert name to match keys in current_data_dict
        if name == 'EEG':
            name = "obci_eeg2"
        if not hasattr(self, 'current_data_dict') or name not in self.current_data_dict:
            messagebox.showwarning('No data', f'No data available for stream: {name}')
            return

        df = self.current_data_dict[name]
        # prepare time axis
        if 'time_stamp' in df.columns:
            t = np.asarray(df['time_stamp'])
        else:
            t = np.arange(len(df))

        # select numeric columns excluding time_stamp
        numeric_cols = [c for c in df.columns if c != 'time_stamp' and np.issubdtype(df[c].dtype, np.number)]
        if not numeric_cols:
            # if no numeric columns, attempt to plot all columns
            numeric_cols = [c for c in df.columns if c != 'time_stamp']

        if not numeric_cols:
            messagebox.showinfo('Nothing to plot', f'No numeric channels found for stream: {name}')
            return

        fig, ax = plt.subplots(figsize=(8, 4))
        # nplot = min(8, len(numeric_cols))
        nplot = len(numeric_cols)
        for i, col in enumerate(numeric_cols[:nplot]):
            y = np.asarray(df[col])
            ax.plot(t, y + i * np.std(y) * 4, label=str(col))
        ax.set_xlabel('Time')
        ax.set_title(f'{os.path.basename(name)}')
        ax.legend(loc='upper right')
        fig.tight_layout()

        draw_figure(self.canvas_frame, fig)
        self.status_var.set(f'Plotted {nplot} channels from {name}')
        #print(df.columns)

    def plot_eeg_stacked(self, fs = 125, seconds=None,
                        spacing=200.0,  # vertical distance (in µV) between channels
                        figsize=(8, 4)):
        """
        Plot multichannel EEG (columns = channels) as stacked time series.

        Parameters
        ----------
        fs : float
            Sampling frequency in Hz.
        seconds : float or None
            If not None, only the first `seconds` seconds are plotted.
        spacing : float
            Vertical offset between adjacent channels.
        figsize : tuple
            Size of the matplotlib figure.
        """
        df = self.current_data_dict.get("obci_eeg2")
        if df is None:
            messagebox.showwarning('No data', f'No data available for stream: obci_eeg2')
            return
        # Optionally truncate to a given duration
        if seconds is not None:
            n_samples = int(seconds * fs)
            df = df.iloc[:n_samples, :]

        n_samples, n_ch = df.shape
        #t = np.arange(n_samples) / fs
        if 'time_stamp' in df.columns:
            t = np.asarray(df['time_stamp'])
            df = df.drop(columns=['time_stamp'])
        else:
            t = np.arange(len(df)) / fs
        fig, ax = plt.subplots(figsize=figsize)

        # Time window
        t_min, t_max = t[0], t[-1]

        for k, ch_name in enumerate(df.columns):
            y = df[ch_name].values.astype(float)
            ch_name = str(k+1)
            # remove DC offset
            y = y - np.mean(y)
            #y = normalize(y) * spacing * 0.8  # scale to 80% of spacing

            # vertical offset
            y_offset = k * spacing
            ax.plot(t, y + y_offset, linewidth=0.8)

            # left-side channel label
            ax.text(t_min - 0.01 * (t_max - t_min),
                    y_offset,
                    ch_name,
                    va='center', ha='right', fontsize=8)

            # (optional) annotate Vrms on right side
            vrms = np.sqrt(np.mean(y ** 2))
            # ax.text(t_max + 0.01 * (t_max - t_min),
            #         y_offset,
            #         f"{vrms:.1f} µVrms",
            #         va='center', ha='left', fontsize=7)

        ax.set_xlim(t_min, t_max)
        ax.set_yticks([])                      # hide numeric y-axis
        ax.set_xlabel("Time (s)")
        ax.set_title("EEG Time Series (stacked channels)")

        # symmetric vertical limits to include all channels
        ax.set_ylim(-spacing, (n_ch) * spacing)

        plt.tight_layout()
        draw_figure(self.canvas_frame, fig)
        self.status_var.set(f'Plotted {n_ch} channels from EEG stream')

        # Quality checks
        report = assess_advanced_quality(df, window_len=1.0, sfreq=125)
        #print(report)
        report.to_csv('eeg_quality_report.csv', index=False)
        summarize_quality_report_with_idx(report)
        #return fig, ax
    def plot_emotibit(self,spacing=1.0,  # vertical distance (in µV) between channels
                        figsize=(8, 4)):

        actual_ch = self.current_data_dict.keys()
        actual_ch = list(actual_ch)
        for ch in selected_emotibit_ch:
            if ch not in actual_ch:
                messagebox.showwarning('No data', f'No data available for stream: {ch}')
                return
        n_ch = len(selected_emotibit_ch)
        fig, ax = plt.subplots(figsize=figsize)
        flag = True
        for k, ch_name in enumerate(selected_emotibit_ch):
            df = self.current_data_dict[ch_name]
            if 'time_stamp' in df.columns:
                t = np.asarray(df['time_stamp'])
                df = df.drop(columns=['time_stamp'])
            else:
                t = np.arange(len(df)) / 1.0
            y = df[0].values.astype(float)
            # remove DC offset
            y = y - np.mean(y)
            y = normalize(y) * spacing * 0.8  # scale to 80% of spacing

            # vertical offset
            y_offset = k * spacing
            ax.plot(t, y + y_offset, linewidth=0.8)
            if flag:
                t_min, t_max = t[0], t[-1]
                flag = False
            # left-side channel label
            ax.text(t_min - 0.01 * (t_max - t_min),
                    y_offset,
                    ch_name,
                    va='center', ha='right', fontsize=8)

        ax.set_xlim(t_min, t_max)
        ax.set_yticks([])                      # hide numeric y-axis
        ax.set_xlabel("Time (s)")
        ax.set_title("Emotibit Time Series (stacked channels)")

        # symmetric vertical limits to include all channels
        ax.set_ylim(-spacing, (n_ch) * spacing)

        plt.tight_layout()
        draw_figure(self.canvas_frame, fig)
        self.status_var.set(f'Plotted selected {n_ch} channels from Emotibit stream')
        #return fig, ax

    def plot_pupil(self,spacing=1.0,  # vertical distance (in µV) between channels
                        figsize=(8, 4)):
        df = self.current_data_dict.get("pupil_capture")
        if df is None:
            messagebox.showwarning('No data', f'No data available for stream: pupil_capture')
            return
        if 'time_stamp' in df.columns:
            t = np.asarray(df['time_stamp'])
            df = df.drop(columns=['time_stamp'])
        else:
            t = np.arange(len(df)) / 1.0
        
        
        fig, ax = plt.subplots(figsize=figsize)
        selected_ch = ['confidence', 'norm_pos_x', 'norm_pos_y', 'diameter0_3d', 'diameter1_3d', 'diameter0_2d', 'diameter1_2d']
        n_ch = len(selected_ch)
        for k, ch_name in enumerate(selected_ch):
            y = df[ch_name].values.astype(float)
            # remove DC offset
            y = y - np.mean(y)
            y = normalize(y) * spacing * 0.8  # scale to 80% of spacing

            # vertical offset
            y_offset = k * spacing
            ax.plot(t, y + y_offset, linewidth=0.8)
            if k == 0:
                t_min, t_max = t[0], t[-1]
            # left-side channel label
            ax.text(t_min - 0.01 * (t_max - t_min),
                    y_offset,
                    ch_name,
                    va='center', ha='right', fontsize=8)

        ax.set_xlim(t_min, t_max)
        ax.set_yticks([])                      # hide numeric y-axis
        ax.set_xlabel("Time (s)")
        ax.set_title("Pupil Time Series (stacked channels)")

        # symmetric vertical limits to include all channels
        ax.set_ylim(-spacing, (n_ch) * spacing)

        plt.tight_layout()
        draw_figure(self.canvas_frame, fig)
        self.status_var.set(f'Plotted {n_ch} channels from Pupil stream')
        #return fig, ax

def assess_advanced_quality(df, window_len=1.0, sfreq=250):
    # convert data

    ch_types = ['eeg'] * 16
    info = mne.create_info(ch_names=list(channel_mapping.values()), ch_types=ch_types, sfreq=sfreq)
    data_in_volts = df.values.T * 1e-6
    raw = mne.io.RawArray(data_in_volts, info)

    # --- 1. Define Thresholds ---
    PTP_THRESHOLD = 200e-6     # 200 uV (Amplitude)
    FLAT_THRESHOLD = 1e-6      # 1 uV (Disconnect)
    MAINS_FREQ = 60            # US Standard (Use 50 for Europe)
    
    # --- 2. Windowing ---
    events = mne.make_fixed_length_events(raw, duration=window_len)
    epochs = mne.Epochs(raw, events, tmin=0, tmax=window_len, 
                        baseline=None, preload=True, verbose=False)
    
    data = epochs.get_data() # (n_epochs, n_channels, n_times)
    n_epochs, n_channels, n_times = data.shape
    
    quality_report = []

    for i in range(n_epochs):
        epoch_stats = {'onset_time': i * window_len}
        
        for ch_idx, ch_name in enumerate(raw.ch_names):
            signal = data[i, ch_idx, :]
            
            # --- CHECK A: Basic Statistics ---
            ptp = np.ptp(signal)
            std = np.std(signal)
            
            # --- CHECK B: Spectral (Frequency) Checks ---
            # Compute PSD using Welch's method
            freqs, psd = welch(signal, fs=sfreq, nperseg=n_times)
            
            # 1. Mains Hum Check (60Hz relative to 55-65Hz background)
            # Find index of freq closest to 60Hz
            idx_mains = np.argmin(np.abs(freqs - MAINS_FREQ))
            idx_surround = np.where((freqs >= MAINS_FREQ - 5) & (freqs <= MAINS_FREQ + 5))[0]
            
            power_mains = psd[idx_mains]
            power_surround = np.mean(psd[idx_surround])
            
            # Avoid division by zero
            mains_ratio = power_mains / power_surround if power_surround > 0 else 0
            
            # 2. Muscle Check (High Freq Power > 50Hz)
            # Simple heuristic: total power above 50Hz
            idx_high = np.where(freqs > 50)[0]
            muscle_power = np.mean(psd[idx_high])
            
            # --- DECISION LOGIC ---
            status = "GOOD"
            fail_reason = "None"
            
            if ptp > PTP_THRESHOLD:
                status = "BAD"
                fail_reason = "High_Amplitude"
            elif std < FLAT_THRESHOLD:
                status = "BAD"
                fail_reason = "Flatline"
            elif mains_ratio > 3.0: # If 60Hz is 3x stronger than neighbors
                status = "BAD"
                fail_reason = "Mains_Hum_60Hz"
            elif muscle_power > 10e-12: # Threshold depends on units (V^2/Hz)
                # Note: This threshold requires tuning for your specific device gain
                status = "WARN" # Muscle is often transient
                fail_reason = "Muscle_Noise"
            
            # Store results
            epoch_stats[f"{ch_name}_status"] = status
            epoch_stats[f"{ch_name}_reason"] = fail_reason
            
        quality_report.append(epoch_stats)
        
    return pd.DataFrame(quality_report)

def summarize_quality_report_with_idx(df):
    """
    Prints a text-based summary report including Channel Index (1-16).
    """
    name_to_idx = {v: k for k, v in channel_mapping.items()}

    # --- 2. Identify Status Columns ---
    status_cols = [c for c in df.columns if '_status' in c]
    reason_cols = [c for c in df.columns if '_reason' in c]
    
    # --- METRIC 1: GLOBAL HEALTH ---
    clean_epochs = (df[status_cols] == 'GOOD').all(axis=1)
    percent_clean_epochs = clean_epochs.mean() * 100
    
    print("="*50)
    print(f"  DATASET HEALTH REPORT")
    print("="*50)
    print(f"Total Duration:       {len(df)} seconds")
    print(f"Fully Clean Epochs:   {percent_clean_epochs:.1f}%")
    print("-" * 50)

    # --- METRIC 2: CHANNEL LIST (Sorted by Index) ---
    print("\n[ CHANNEL PERFORMANCE ]")
    print(f"{'Idx':<4} | {'Channel':<8} | {'Quality':<10} | {'Status'}")
    print("-" * 45)
    
    ch_stats = []
    for col in status_cols:
        ch_name = col.replace('_status', '')
        pct_good = (df[col] == 'GOOD').mean() * 100
        idx = name_to_idx.get(ch_name, 99) # Default to 99 if unknown
        ch_stats.append((idx, ch_name, pct_good))
    
    # --- CHANGE: Sort by Index (x[0]) instead of Quality ---
    ch_stats.sort(key=lambda x: x[0])
    
    for idx, name, pct in ch_stats:
        flag = "✅" if pct > 80 else "⚠️" if pct > 50 else "❌"
        # If idx is 99 (unknown), print '?'
        idx_str = str(idx) if idx != 99 else "?"
        print(f"{idx_str:<4} | {name:<8} | {pct:>5.1f}%     | {flag}")

    # --- METRIC 3: DIAGNOSTICS ---
    print("\n[ FAILURE DIAGNOSTICS ]")
    all_reasons = df[reason_cols].values.flatten()
    failures = [r for r in all_reasons if r != 'None']
    
    if len(failures) == 0:
        print("No artifacts detected.")
    else:
        failure_counts = pd.Series(failures).value_counts()
        total_failures = len(failures)
        print(f"{'Reason':<20} | {'Count':<8} | {'Impact'}")
        print("-" * 45)
        for reason, count in failure_counts.items():
            print(f"{reason:<20} | {count:<8} | {(count/total_failures)*100:.1f}%")

    print("="*50)

def main():
    app = XDFViewer()
    app.mainloop()


if __name__ == '__main__':
    main()
