const options=new Set(['auto','lan','wan']);
const query=new URLSearchParams(location.search);
let stored;
try{stored=localStorage.getItem('fielddeck.video.profile');}catch{}
let selection=options.has(query.get('video'))?query.get('video'):options.has(stored)?stored:'auto';
const active=new Map();
let previous=null;

export const jpegOnly=query.get('videoCodec')==='jpeg';
export const preferredQuality=()=>selection;
export function preferQuality(mode) {
  if(options.has(mode)){
    selection=mode;
    try{localStorage.setItem('fielddeck.video.profile',mode);}catch{}
  }
}

export function startingProfile(mode) {
  if(mode!=='auto')return mode;
  if(previous)return previous;
  // A loopback endpoint can be a forwarded connection. Start conservatively
  // there, then use measurements over the actual video path.
  const host=location.hostname;
  return /^(?:10\.|192\.168\.|172\.(?:1[6-9]|2\d|3[01])\.)/.test(host)?'lan':'wan';
}
export function reportProfile(id,profile) {
  if(profile){active.set(id,profile);previous=profile;}else active.delete(id);
  queueMicrotask(()=>window.dispatchEvent(new Event('fielddeck:video-profile')));
}
export function telemetryProfile() {
  if([...active.values()].includes('wan'))return 'wan';
  return active.values().next().value||startingProfile(selection);
}
