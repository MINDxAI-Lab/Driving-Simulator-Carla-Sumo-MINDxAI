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

try:
    import pyxdf
except Exception:
    pyxdf = None


ROOT = os.path.join(os.path.dirname(__file__), "Data")

######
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
        self.title('XDF Viewer - BIDS File Browser')
        self.geometry('1200x500')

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
        # Main container
        main = ttk.Frame(self)
        main.pack(fill='both', expand=True, padx=10, pady=10)

        # --- LEFT PANEL: BIDS FORM ---
        left = ttk.LabelFrame(main, text='BIDS File Browser', padding=10)
        left.pack(side='left', fill='y', padx=(0, 10))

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
        right.pack(side='left', fill='both', expand=True)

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

    def prefill(self):
        """Prefill form fields with default BIDS values."""
        self.participant_var.set('P001')
        self.session_var.set('S000')
        self.run_var.set('1')
        self.modality_var.set('eeg')

    def refresh_file_list(self):
        """Rescan the Data folder for all .xdf files."""
        self.all_xdf_files = find_xdf_files(self.root_dir) if os.path.isdir(self.root_dir) else []
        # Don't apply filters automatically - wait for Search button click
        self.status_var.set(f'Found {len(self.all_xdf_files)} total files. Click Search to filter.')

    def apply_filters(self):
        """Filter files based on current form inputs and update listbox."""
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
        self.participant_var.set('')
        self.session_var.set('')
        self.run_var.set('')
        self.modality_var.set('')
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
                # for k in keys:
                #     self.stream_info.insert(tk.END, k)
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
        self.plot_selected_stream()

    def filter_stream_emotibit(self):
        """Filter streams to show only Emotibit."""
        self.stream_combo.set('Emotibit')
        self.plot_selected_stream()

    def filter_stream_pupil(self):
        """Filter streams to show only Pupil."""
        self.stream_combo.set('Pupil')
        self.plot_selected_stream()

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


def main():
    app = XDFViewer()
    app.mainloop()


if __name__ == '__main__':
    main()
